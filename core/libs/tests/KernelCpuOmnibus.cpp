// PERF-RT-186..190: unit tests for TTS AddressMutex::is_locked(), TimedWait::Condition untimed
// WaitOnAddress + refcounted unlock-before-signal + mixed timed/untimed waits, NowNanos fast path,
// EventFlag immediate fast path / timeout=0, and PthreadSem / PosixSem waiter-guarded wakeups.
#include "prx/libkernel/Pthread/include/AddressMutex.hpp"
#include "prx/libkernel/Pthread/include/Pthread.hpp"
#include "prx/libkernel/Time/include/TimedWait.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <thread>
#include <vector>

extern "C" {
int APS5_VABI sceKernelCreateEventFlag(KernelEventFlag* ef, const char* name, uint32_t attr, uint64_t init_pattern, const void* param);
int APS5_VABI sceKernelDeleteEventFlag(KernelEventFlag ef);
int APS5_VABI sceKernelSetEventFlag(KernelEventFlag ef, uint64_t bit_pattern);
int APS5_VABI sceKernelWaitEventFlag(KernelEventFlag ef, uint64_t bit_pattern, uint32_t wait_mode, uint64_t* result_pat, KernelUseconds* timeout);
int APS5_VABI scePthreadSemInit(PthreadSem* sem, int flag, unsigned int value, const char* name);
int APS5_VABI scePthreadSemDestroy(PthreadSem* sem);
int APS5_VABI scePthreadSemPost(PthreadSem* sem);
int APS5_VABI scePthreadSemWait(PthreadSem* sem);
int APS5_VABI scePthreadSemTimedwait(PthreadSem* sem, KernelUseconds usec);
int APS5_VABI scePthreadSemGetvalue(PthreadSem* sem, int* value);
void KernelTraceWait_nid_postfix(const char*, const void*, std::uint64_t, bool) {}
}

bool KernelWaitTraceNeeded() { return false; }

namespace {

int failures = 0;

void Expect(bool cond, const char* expr, int line) {
    if (cond) return;
    std::printf("FAIL line %d: %s\n", line, expr);
    ++failures;
}

#define CHECK(cond) Expect((cond), #cond, __LINE__)

constexpr int SCE_OK = 0;
constexpr int SCE_KERNEL_ERROR_ETIMEDOUT = 0x8002003C;
constexpr uint32_t EVF_ATTR_MULTI = 0x20;
constexpr uint32_t EVF_WAITMODE_AND = 0x01;
constexpr uint32_t EVF_WAITMODE_CLEAR_PAT = 0x20;

void TestAddressMutexIsLocked() {
    RytyThreads::AddressMutex mtx;
    CHECK(!mtx.is_locked());
    CHECK(mtx.try_lock());
    CHECK(mtx.is_locked());
    mtx.unlock();
    CHECK(!mtx.is_locked());

    RytyThreads::AddressRecursiveMutex rmtx;
    CHECK(!rmtx.is_locked());
    rmtx.lock();
    CHECK(rmtx.is_locked());
    rmtx.lock();
    CHECK(rmtx.is_locked());
    rmtx.unlock();
    CHECK(rmtx.is_locked());
    rmtx.unlock();
    CHECK(!rmtx.is_locked());
}

void TestNowNanosMonotonic() {
    std::uint64_t prev = TimedWait::NowNanos();
    CHECK(prev > 0);
    for (int i = 0; i < 10000; ++i) {
        const std::uint64_t cur = TimedWait::NowNanos();
        CHECK(cur >= prev);
        prev = cur;
    }
    const std::uint64_t t0 = TimedWait::NowNanos();
    TimedWait::SleepNanos(2000000ULL);
    const std::uint64_t t1 = TimedWait::NowNanos();
    CHECK(t1 >= t0 + 1000000ULL);
}

void TestConditionUntimedAndMixedStress() {
    RytyThreads::AddressMutex mtx;
    TimedWait::Condition cv;

    // 1. Mixed untimed + timed waits on the same thread (exercises lazy handle init + state reuse).
    {
        bool ready = false;
        std::thread waker([&] {
            std::this_thread::sleep_for(std::chrono::milliseconds(3));
            {
                std::lock_guard lk(mtx);
                ready = true;
            }
            cv.NotifyOne();
        });
        std::unique_lock lk(mtx);
        cv.Wait(lk, [&] { return ready; });
        CHECK(ready);
        waker.join();
    }
    {
        bool ready = false;
        std::unique_lock lk(mtx);
        const bool ok = cv.WaitUntil(lk, TimedWait::DeadlineNanos(5000), [&] { return ready; });
        CHECK(!ok);
    }
    {
        bool ready = false;
        std::thread waker([&] {
            std::this_thread::sleep_for(std::chrono::milliseconds(3));
            {
                std::lock_guard lk(mtx);
                ready = true;
            }
            cv.NotifyOne();
        });
        std::unique_lock lk(mtx);
        const bool ok = cv.WaitUntil(lk, TimedWait::DeadlineNanos(200000), [&] { return ready; });
        CHECK(ok && ready);
        waker.join();
    }

    // 2. Short-lived thread exit stress: threads exit immediately after NotifyAll wakes them,
    // verifying refcounted Waiter lifetime with unlock-before-signal.
    for (int round = 0; round < 32; ++round) {
        bool go = false;
        std::atomic<int> waiting{0};
        std::atomic<int> done{0};
        constexpr int N = 4;
        std::vector<std::thread> workers;
        workers.reserve(N);
        for (int i = 0; i < N; ++i) {
            workers.emplace_back([&] {
                std::unique_lock lk(mtx);
                waiting.fetch_add(1, std::memory_order_release);
                cv.Wait(lk, [&] { return go; });
                done.fetch_add(1, std::memory_order_relaxed);
            });
        }
        while (waiting.load(std::memory_order_acquire) < N) std::this_thread::yield();
        {
            std::lock_guard lk(mtx);
            go = true;
        }
        cv.NotifyAll();
        for (auto& w : workers) w.join();
        CHECK(done.load() == N);
    }
}

void TestEventFlagFastPath() {
    KernelEventFlag ef = nullptr;
    CHECK(sceKernelCreateEventFlag(&ef, "omnibus", EVF_ATTR_MULTI, 0x3, nullptr) == SCE_OK);

    // Immediate satisfied fast path preserves timeout and consumes bits.
    uint64_t out = 0;
    KernelUseconds timeout = 50000;
    CHECK(sceKernelWaitEventFlag(ef, 0x1, EVF_WAITMODE_AND | EVF_WAITMODE_CLEAR_PAT, &out, &timeout) == SCE_OK);
    CHECK(out == 0x3);
    CHECK(timeout == 50000);

    // Zero-timeout unsatisfied fast path returns ETIMEDOUT immediately.
    timeout = 0;
    CHECK(sceKernelWaitEventFlag(ef, 0x1, EVF_WAITMODE_AND, &out, &timeout) == SCE_KERNEL_ERROR_ETIMEDOUT);
    CHECK(out == 0x2);

    // Blocking wakeup still works.
    std::thread setter([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
        sceKernelSetEventFlag(ef, 0x1);
    });
    timeout = 200000;
    CHECK(sceKernelWaitEventFlag(ef, 0x1, EVF_WAITMODE_AND | EVF_WAITMODE_CLEAR_PAT, &out, &timeout) == SCE_OK);
    CHECK((out & 0x1) != 0);
    setter.join();

    CHECK(sceKernelDeleteEventFlag(ef) == SCE_OK);
}

void TestPthreadSemFastPath() {
    PthreadSem sem = nullptr;
    CHECK(scePthreadSemInit(&sem, 0, 2, "omnibus") == SCE_OK);

    // Uncontended fast paths skip condition variable and deadline calculation.
    CHECK(scePthreadSemWait(&sem) == SCE_OK);
    CHECK(scePthreadSemTimedwait(&sem, 10000) == SCE_OK);
    CHECK(scePthreadSemTimedwait(&sem, 0) == SCE_KERNEL_ERROR_ETIMEDOUT);

    // Waiter-guarded post wakes blocked waiter and uncontended post skips NotifyOne.
    std::atomic<int> consumed{0};
    std::thread consumer([&] {
        for (int i = 0; i < 64; ++i) {
            if (scePthreadSemWait(&sem) == SCE_OK) {
                consumed.fetch_add(1, std::memory_order_relaxed);
            }
        }
    });
    for (int i = 0; i < 64; ++i) {
        CHECK(scePthreadSemPost(&sem) == SCE_OK);
        if ((i & 7) == 0) std::this_thread::yield();
    }
    consumer.join();
    CHECK(consumed.load() == 64);

    int val = -1;
    CHECK(scePthreadSemGetvalue(&sem, &val) == SCE_OK);
    CHECK(val == 0);
    CHECK(scePthreadSemDestroy(&sem) == SCE_OK);
}

}  // namespace

int main() {
    TestAddressMutexIsLocked();
    TestNowNanosMonotonic();
    TestConditionUntimedAndMixedStress();
    TestEventFlagFastPath();
    TestPthreadSemFastPath();
    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    return 0;
}
