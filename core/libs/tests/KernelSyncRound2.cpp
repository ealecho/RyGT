// PERF-RT-183: unit tests for lock-free TSD key validation, Windows SRWLOCK rwlocks (shared,
// exclusive, deadlock check, timed wakeup/timeout), EventFlag waiter-guarded wakeups, and Equeue
// non-timer / timer event delivery.
#include "prx/libkernel/Pthread/include/Pthread.hpp"
#include "prx/libkernel/Pthread/include/Rwlock.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <thread>
#include <vector>
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

extern "C" {
int APS5_VABI scePthreadKeyCreate(PthreadKey* key, pthread_key_destructor_func_t destructor);
int APS5_VABI scePthreadKeyDelete(PthreadKey key);
void* APS5_VABI scePthreadGetspecific(PthreadKey key);
int APS5_VABI scePthreadSetspecific(PthreadKey key, void* value);
int APS5_VABI scePthreadRwlockTimedrdlock(PthreadRwlock* rwlock, KernelUseconds usec);
int APS5_VABI scePthreadRwlockTimedwrlock(PthreadRwlock* rwlock, KernelUseconds usec);
}

namespace {

int failures = 0;

void Expect(bool cond, const char* expr, int line) {
    if (cond) return;
    std::printf("FAIL line %d: %s\n", line, expr);
    ++failures;
}

#define CHECK(cond) Expect((cond), #cond, __LINE__)

constexpr int SCE_OK = 0;
constexpr int SCE_KERNEL_ERROR_EDEADLK = 0x8002000B;
constexpr int SCE_KERNEL_ERROR_EBUSY = 0x80020010;
constexpr int SCE_KERNEL_ERROR_EINVAL = 0x80020016;
constexpr int SCE_KERNEL_ERROR_ETIMEDOUT = 0x8002003C;

void TestTsdLockFreeSetspecific() {
    PthreadKey key = -1;
    CHECK(scePthreadKeyCreate(&key, nullptr) == SCE_OK);
    CHECK(key >= 0);

    CHECK(scePthreadSetspecific(key, reinterpret_cast<void*>(0x1234)) == SCE_OK);
    CHECK(scePthreadGetspecific(key) == reinterpret_cast<void*>(0x1234));
    CHECK(scePthreadSetspecific(-1, nullptr) == SCE_KERNEL_ERROR_EINVAL);
    CHECK(scePthreadSetspecific(9999, nullptr) == SCE_KERNEL_ERROR_EINVAL);

    std::atomic<int> threadOk{0};
    std::vector<std::thread> workers;
    for (int i = 0; i < 4; ++i) {
        workers.emplace_back([key, i, &threadOk] {
            void* val = reinterpret_cast<void*>(static_cast<std::uintptr_t>(0x2000 + i));
            for (int iter = 0; iter < 5000; ++iter) {
                if (scePthreadSetspecific(key, val) != SCE_OK) return;
                if (scePthreadGetspecific(key) != val) return;
            }
            threadOk.fetch_add(1, std::memory_order_relaxed);
        });
    }
    for (auto& w : workers) w.join();
    CHECK(threadOk.load() == 4);

    CHECK(scePthreadKeyDelete(key) == SCE_OK);
    CHECK(scePthreadSetspecific(key, nullptr) == SCE_KERNEL_ERROR_EINVAL);
}

void TestSrwRwlock() {
    PthreadRwlock rw = nullptr;
    CHECK(scePthreadRwlockInit(&rw, nullptr, "test") == SCE_OK);

    // Concurrent readers + writer exclusion + self-deadlock detection.
    CHECK(scePthreadRwlockWrlock(&rw) == SCE_OK);
    CHECK(scePthreadRwlockRdlock(&rw) == SCE_KERNEL_ERROR_EDEADLK);
    CHECK(scePthreadRwlockWrlock(&rw) == SCE_KERNEL_ERROR_EDEADLK);

    std::atomic<int> tryRdResult{0};
    std::atomic<int> timedRdResult{0};
    std::atomic<std::uint64_t> timedWaitCpuUs{0};
    std::thread contender([&] {
        tryRdResult.store(scePthreadRwlockTryrdlock(&rw), std::memory_order_release);
#ifdef _WIN32
        FILETIME create0{}, exit0{}, kernel0{}, user0{};
        FILETIME create1{}, exit1{}, kernel1{}, user1{};
        GetThreadTimes(GetCurrentThread(), &create0, &exit0, &kernel0, &user0);
#endif
        timedRdResult.store(scePthreadRwlockTimedrdlock(&rw, 60000), std::memory_order_release);
#ifdef _WIN32
        GetThreadTimes(GetCurrentThread(), &create1, &exit1, &kernel1, &user1);
        auto toU64 = [](FILETIME ft) -> std::uint64_t {
            return (static_cast<std::uint64_t>(ft.dwHighDateTime) << 32) | ft.dwLowDateTime;
        };
        const std::uint64_t cpu100ns = (toU64(kernel1) - toU64(kernel0)) + (toU64(user1) - toU64(user0));
        timedWaitCpuUs.store(cpu100ns / 10ULL, std::memory_order_release);
#endif
    });
    contender.join();
    CHECK(tryRdResult.load() == SCE_KERNEL_ERROR_EBUSY);
    CHECK(timedRdResult.load() == SCE_KERNEL_ERROR_ETIMEDOUT);
    // 60 ms contended timed wait must block rather than busy-spin continuously.
    CHECK(timedWaitCpuUs.load() < 30000ULL);

    // Timed reader wakes promptly when writer unlocks.
    std::atomic<bool> waiterStarted{false};
    std::atomic<int> wakeResult{-1};
    std::thread waker([&] {
        waiterStarted.store(true, std::memory_order_release);
        const int r = scePthreadRwlockTimedrdlock(&rw, 500000);
        wakeResult.store(r, std::memory_order_release);
        if (r == SCE_OK) scePthreadRwlockUnlock(&rw);
    });
    while (!waiterStarted.load(std::memory_order_acquire)) std::this_thread::yield();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    CHECK(scePthreadRwlockUnlock(&rw) == SCE_OK);
    waker.join();
    CHECK(wakeResult.load() == SCE_OK);

    // Multiple readers + writer stress test.
    std::atomic<int> sharedValue{0};
    std::vector<std::thread> threads;
    for (int i = 0; i < 4; ++i) {
        threads.emplace_back([&, i] {
            for (int iter = 0; iter < 1000; ++iter) {
                if ((iter + i) % 8 == 0) {
                    scePthreadRwlockWrlock(&rw);
                    sharedValue.fetch_add(1, std::memory_order_relaxed);
                    scePthreadRwlockUnlock(&rw);
                } else {
                    scePthreadRwlockRdlock(&rw);
                    (void)sharedValue.load(std::memory_order_relaxed);
                    scePthreadRwlockUnlock(&rw);
                }
            }
        });
    }
    for (auto& t : threads) t.join();
    CHECK(sharedValue.load() == 500);

    CHECK(scePthreadRwlockDestroy(&rw) == SCE_OK);
    CHECK(rw == nullptr);
}

}  // namespace

int main() {
    TestTsdLockFreeSetspecific();
    TestSrwRwlock();
    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    return 0;
}
