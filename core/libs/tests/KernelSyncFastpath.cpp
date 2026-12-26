// PERF-RT-177: unit and stress tests for CurrentOwnerId(), TimedWait::Condition's user-space
// spin-tail signal path (no leftover event state across consecutive waits), and Semaphore's
// uncontended fast path, multi-token wakeup safety and delete-waiter handoff.
#include "prx/libkernel/Pthread/include/AddressMutex.hpp"
#include "prx/libkernel/Semaphore/include/Semaphore.hpp"
#include "prx/libkernel/Time/include/TimedWait.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <thread>
#include <vector>

// Stubs for symbols Semaphore.cpp references from Time.cpp when linked standalone.
bool KernelDiagEnabled() { return false; }
bool KernelWaitTraceNeeded() { return false; }
extern "C" void KernelTraceWait_nid_postfix(const char*, const void*, std::uint64_t, bool) {}

namespace {

int failures = 0;

void Expect(bool cond, const char* expr, int line) {
    if (cond) return;
    std::printf("FAIL line %d: %s\n", line, expr);
    ++failures;
}

#define CHECK(cond) Expect((cond), #cond, __LINE__)

void TestOwnerId() {
    const std::uint64_t mainId = RytyThreads::CurrentOwnerId();
    CHECK(mainId != 0);
    CHECK(RytyThreads::CurrentOwnerId() == mainId);

    std::atomic<std::uint64_t> otherId{0};
    std::thread t([&] { otherId.store(RytyThreads::CurrentOwnerId(), std::memory_order_release); });
    t.join();
    CHECK(otherId.load(std::memory_order_acquire) != 0);
    CHECK(otherId.load(std::memory_order_acquire) != mainId);
}

void TestTimedWaitSpinTailAndEventReset() {
    RytyThreads::AddressMutex mtx;
    TimedWait::Condition cv;

    // 1. Repeated short waits (<= 200 us, fully inside LEAD_NANOS spin tail) that time out must
    //    return false and never leave waiter->event signaled.
    for (int i = 0; i < 20; ++i) {
        bool ready = false;
        std::unique_lock<RytyThreads::AddressMutex> lock(mtx);
        const bool ok = cv.WaitUntil(lock, TimedWait::DeadlineNanos(150), [&] { return ready; });
        CHECK(!ok);
    }

    // 2. Repeated handoffs signaled while the waiter is inside the 250 us spin tail must succeed
    //    AND must cleanly consume the auto-reset event so the immediately following non-predicate
    //    timeout wait on the Windows event path does not wake early from a stale event.
    int spinTailHits = 0;
    for (int round = 0; round < 50; ++round) {
        bool ready = false;
        std::atomic<bool> waiting{false};
        std::thread waker([&] {
            while (!waiting.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            const std::uint64_t target = TimedWait::NowNanos() + 40000ULL;
            while (TimedWait::NowNanos() < target) {
                std::this_thread::yield();
            }
            std::lock_guard<RytyThreads::AddressMutex> lock(mtx);
            ready = true;
            cv.NotifyOne();
        });

        {
            std::unique_lock<RytyThreads::AddressMutex> lock(mtx);
            waiting.store(true, std::memory_order_release);
            // 240 us deadline stays strictly inside LEAD_NANOS (250 us) so WaitEventUntil runs the
            // user-space atomic signal spin loop rather than the bulk WaitForMultipleObjects path.
            const bool ok = cv.WaitUntil(lock, TimedWait::DeadlineNanos(240), [&] { return ready; });
            if (ok && ready) {
                ++spinTailHits;
            }
        }
        waker.join();

        // Immediately do a timeout wait on the SAME thread-local Waiter to ensure event was reset.
        {
            std::unique_lock<RytyThreads::AddressMutex> lock(mtx);
            const std::uint64_t start = TimedWait::NowNanos();
#ifdef _WIN32
            if (!TimedWait::Coarse()) {
                // Non-predicate WaitUntil catches any stale auto-reset event left signaled.
                const bool signaled = cv.WaitUntil(lock, TimedWait::DeadlineNanos(1000));
                const std::uint64_t elapsed = TimedWait::NowNanos() - start;
                CHECK(!signaled);
                CHECK(elapsed >= 500000ULL);
            } else
#endif
            {
                const bool ok = cv.WaitUntil(lock, TimedWait::DeadlineNanos(1000), [] { return false; });
                const std::uint64_t elapsed = TimedWait::NowNanos() - start;
                CHECK(!ok);
                CHECK(elapsed >= 500000ULL);
            }
        }
    }
    CHECK(spinTailHits > 0);
}

void TestSemaphoreFastPathAndMultiWaiter() {
    // 1. Uncontended fast path.
    KernelSema sem = nullptr;
    CHECK(sceKernelCreateSema(&sem, "fast", 0, 3, 10, nullptr) == KERNEL_SEMA_OK);
    CHECK(sceKernelWaitSema(sem, 1, nullptr) == KERNEL_SEMA_OK);
    CHECK(sceKernelWaitSema(sem, 2, nullptr) == KERNEL_SEMA_OK);
    KernelUseconds shortTimeout = 200;
    CHECK(sceKernelWaitSema(sem, 1, &shortTimeout) == SCE_KERNEL_ERROR_ETIMEDOUT);
    CHECK(sceKernelDeleteSema(sem) == KERNEL_SEMA_OK);

    // 2. Single-token signals with 4 sleeping workers (tests NotifyOne path).
    sem = nullptr;
    constexpr int kWorkers = 4;
    constexpr int kTotalTokens = 40;
    CHECK(sceKernelCreateSema(&sem, "pool", 0, 0, kTotalTokens, nullptr) == KERNEL_SEMA_OK);
    std::atomic<int> consumed{0};
    std::vector<std::thread> workers;
    for (int i = 0; i < kWorkers; ++i) {
        workers.emplace_back([&] {
            for (int k = 0; k < kTotalTokens / kWorkers; ++k) {
                if (sceKernelWaitSema(sem, 1, nullptr) == KERNEL_SEMA_OK) {
                    consumed.fetch_add(1, std::memory_order_relaxed);
                }
            }
        });
    }
    for (int i = 0; i < kTotalTokens; ++i) {
        CHECK(sceKernelSignalSema(sem, 1) == KERNEL_SEMA_OK);
    }
    for (auto& w : workers) w.join();
    CHECK(consumed.load() == kTotalTokens);
    CHECK(sceKernelDeleteSema(sem) == KERNEL_SEMA_OK);

    // 3. Multi-token waiter (need=2) queued ahead of single-token waiter (need=1): signaling 1
    //    token must still wake the need=1 waiter (verifies multiWaiterCount -> NotifyAll).
    sem = nullptr;
    CHECK(sceKernelCreateSema(&sem, "multi", 0, 0, 10, nullptr) == KERNEL_SEMA_OK);
    std::atomic<bool> multiGot{false};
    std::atomic<bool> singleGot{false};
    std::thread multiWaiter([&] {
        KernelUseconds t = 500000;
        if (sceKernelWaitSema(sem, 2, &t) == KERNEL_SEMA_OK) multiGot.store(true);
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    std::thread singleWaiter([&] {
        KernelUseconds t = 500000;
        if (sceKernelWaitSema(sem, 1, &t) == KERNEL_SEMA_OK) singleGot.store(true);
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    CHECK(sceKernelSignalSema(sem, 1) == KERNEL_SEMA_OK);
    singleWaiter.join();
    CHECK(singleGot.load());
    CHECK(sceKernelSignalSema(sem, 2) == KERNEL_SEMA_OK);
    multiWaiter.join();
    CHECK(multiGot.load());
    CHECK(sceKernelDeleteSema(sem) == KERNEL_SEMA_OK);

    // 4. Delete while a waiter is blocked: wait for waiterCount == 1 deterministically before
    //    deleting, then verify the waiter returns EACCES and delete returns cleanly.
    sem = nullptr;
    CHECK(sceKernelCreateSema(&sem, "del", 0, 0, 4, nullptr) == KERNEL_SEMA_OK);
    std::atomic<int> waitRc{0};
    std::thread blocked([&] { waitRc.store(sceKernelWaitSema(sem, 1, nullptr)); });
    for (;;) {
        bool registered = false;
        {
            std::lock_guard<RytyThreads::AddressMutex> lock(sem->mutex);
            registered = sem->waiterCount == 1;
        }
        if (registered) break;
        std::this_thread::yield();
    }
    CHECK(sceKernelDeleteSema(sem) == KERNEL_SEMA_OK);
    blocked.join();
    CHECK(waitRc.load() == SCE_KERNEL_ERROR_EACCES);
}

}  // namespace

int main() {
    TestOwnerId();
    TestTimedWaitSpinTailAndEventReset();
    TestSemaphoreFastPathAndMultiWaiter();
    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    return 0;
}
