#include "prx/libkernel/Time/include/TimedWait.hpp"

#include <atomic>
#include <cstdlib>
#include <limits>

#ifdef _WIN32
#include <windows.h>
#else
#include <cerrno>
#include <time.h>
#endif

namespace TimedWait {

namespace {

constexpr std::uint64_t YIELD_BELOW_NANOS = 50000ULL;
// PERF-RT-177: 250 us covers high-res waitable timer wakeup jitter while halving spin-tail burn.
constexpr std::uint64_t LEAD_NANOS = 250000ULL;

#ifdef _WIN32

void WINAPI DestroyWaiter(void* value);

DWORD WaiterSlotIndex() {
    static const DWORD index = FlsAlloc(DestroyWaiter);
    return index;
}

HANDLE CreateHighResolutionTimer() {
    return CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
}

bool TimerWait(HANDLE timer, std::uint64_t nanos) {
    if (!timer) return false;
    LARGE_INTEGER due{};
    due.QuadPart = -static_cast<LONGLONG>(nanos / 100ULL);
    if (due.QuadPart == 0) due.QuadPart = -1;
    if (!SetWaitableTimer(timer, &due, 0, nullptr, nullptr, FALSE)) return false;
    return WaitForSingleObject(timer, INFINITE) == WAIT_OBJECT_0;
}

DWORD WholeMilliseconds(std::uint64_t nanos) {
    const std::uint64_t millis = nanos / 1000000ULL;
    return millis == 0 ? 1u : static_cast<DWORD>(millis > 0xFFFFFFFEULL ? 0xFFFFFFFEULL : millis);
}

void SleepNanosCoarse(std::uint64_t nanos) {
    if (nanos < YIELD_BELOW_NANOS) {
        SwitchToThread();
        return;
    }
    thread_local HANDLE timer = CreateHighResolutionTimer();
    if (TimerWait(timer, nanos)) return;
    Sleep(static_cast<DWORD>((nanos + 999999ULL) / 1000000ULL));
}

#endif

}  // namespace

#ifdef _WIN32

constexpr std::uint32_t WAITER_QUEUED = 0;
constexpr std::uint32_t WAITER_SLEEPING = 1;
constexpr std::uint32_t WAITER_SIGNALED = 2;

struct Waiter {
    HANDLE event = nullptr;
    HANDLE timer = nullptr;
    Waiter* previous = nullptr;
    Waiter* next = nullptr;
    bool queued = false;
    bool timed = false;
    // PERF-RT-188: 3-state futex word for untimed WaitOnAddress waits and timed spin-tail polling.
    std::atomic<std::uint32_t> state{WAITER_QUEUED};
    // Reference count keeps Waiter alive while a notifier signals outside queueLock even if the
    // woken thread exits immediately.
    std::atomic<std::uint32_t> refs{1};
    DWORD thread_id = GetCurrentThreadId();

    void EnsureTimedHandles() {
        if (!event) event = CreateEventW(nullptr, FALSE, FALSE, nullptr);
        if (!timer) timer = CreateHighResolutionTimer();
    }

    void Release() noexcept {
        if (refs.fetch_sub(1, std::memory_order_acq_rel) == 1) {
            delete this;
        }
    }

    ~Waiter() {
        if (event) CloseHandle(event);
        if (timer) CloseHandle(timer);
    }
};

namespace {

void WINAPI DestroyWaiter(void* value) {
    static_cast<Waiter*>(value)->Release();
}

void SignalWaiter(Waiter* waiter) noexcept {
    if (waiter->timed) {
        waiter->state.store(WAITER_SIGNALED, std::memory_order_release);
        SetEvent(waiter->event);
    } else {
        const std::uint32_t prev = waiter->state.exchange(WAITER_SIGNALED, std::memory_order_acq_rel);
        if (prev == WAITER_SLEEPING) {
            RytyThreads::AddressWaitDetail::WakeOne(waiter->state);
        }
    }
    waiter->Release();
}

Waiter* ThisThreadWaiter() {
    thread_local Waiter* waiter = nullptr;
    if (!waiter) {
        waiter = new Waiter();
        const DWORD slot = WaiterSlotIndex();
        if (slot != FLS_OUT_OF_INDEXES) FlsSetValue(slot, waiter);
    }
    return waiter;
}

bool EventSet(HANDLE event, DWORD milliseconds) {
    return WaitForSingleObject(event, milliseconds) == WAIT_OBJECT_0;
}

bool WaitEventUntil(Waiter* waiter, std::uint64_t deadlineNanos) {
    for (;;) {
        if (waiter->state.load(std::memory_order_acquire) == WAITER_SIGNALED) {
            WaitForSingleObject(waiter->event, INFINITE);
            return true;
        }
        const std::uint64_t now = NowNanos();
        if (now >= deadlineNanos) return false;
        const std::uint64_t remaining = deadlineNanos - now;
        if (remaining > LEAD_NANOS) {
            const std::uint64_t bulk = remaining - LEAD_NANOS;
            LARGE_INTEGER due{};
            due.QuadPart = -static_cast<LONGLONG>(bulk / 100ULL);
            if (waiter->timer && SetWaitableTimer(waiter->timer, &due, 0, nullptr, nullptr, FALSE)) {
                HANDLE handles[2] = {waiter->event, waiter->timer};
                if (WaitForMultipleObjects(2, handles, FALSE, INFINITE) == WAIT_OBJECT_0) return true;
                continue;
            }
            if (EventSet(waiter->event, WholeMilliseconds(bulk))) return true;
            continue;
        }
        YieldProcessor();
    }
}

}  // namespace

Waiter* Condition::enqueue(bool timed) {
    Waiter* waiter = ThisThreadWaiter();
    if (timed) waiter->EnsureTimedHandles();
    std::lock_guard lock(queueLock);
    waiter->timed = timed;
    waiter->state.store(WAITER_QUEUED, std::memory_order_relaxed);
    waiter->queued = true;
    waiter->next = nullptr;
    waiter->previous = tail;
    if (tail) tail->next = waiter;
    else head = waiter;
    tail = waiter;
    return waiter;
}

void Condition::unlink(Waiter* waiter) {
    if (waiter->previous) waiter->previous->next = waiter->next;
    else head = waiter->next;
    if (waiter->next) waiter->next->previous = waiter->previous;
    else tail = waiter->previous;
    waiter->previous = nullptr;
    waiter->next = nullptr;
    waiter->queued = false;
}

void Condition::waitSignal(Waiter* waiter) {
    if (waiter->state.load(std::memory_order_acquire) == WAITER_SIGNALED) return;
    std::uint32_t expected = WAITER_QUEUED;
    if (waiter->state.compare_exchange_strong(expected, WAITER_SLEEPING, std::memory_order_acq_rel, std::memory_order_acquire)) {
        while (waiter->state.load(std::memory_order_acquire) != WAITER_SIGNALED) {
            RytyThreads::AddressWaitDetail::Wait(waiter->state, WAITER_SLEEPING, RytyThreads::AddressWaitDetail::Forever);
        }
    }
}

bool Condition::waitSignalUntil(Waiter* waiter, std::uint64_t deadlineNanos) {
    if (WaitEventUntil(waiter, deadlineNanos)) return true;
    {
        std::lock_guard lock(queueLock);
        if (waiter->queued) {
            unlink(waiter);
            return false;
        }
    }
    WaitForSingleObject(waiter->event, INFINITE);
    return true;
}

void Condition::NotifyOne() {
    if (Coarse()) {
        coarse->notify_one();
        return;
    }
    Waiter* waiter = nullptr;
    {
        std::lock_guard lock(queueLock);
        waiter = head;
        if (!waiter) return;
        unlink(waiter);
        waiter->refs.fetch_add(1, std::memory_order_relaxed);
    }
    SignalWaiter(waiter);
}

bool Condition::NotifyThread(std::uint32_t thread_id) {
    if (Coarse()) return false;
    Waiter* found = nullptr;
    {
        std::lock_guard lock(queueLock);
        for (Waiter* waiter = head; waiter; waiter = waiter->next) {
            if (waiter->thread_id != thread_id) continue;
            unlink(waiter);
            waiter->refs.fetch_add(1, std::memory_order_relaxed);
            found = waiter;
            break;
        }
    }
    if (!found) return false;
    SignalWaiter(found);
    return true;
}

void Condition::NotifyAll() {
    if (Coarse()) {
        coarse->notify_all();
        return;
    }
    Waiter* batch = nullptr;
    {
        std::lock_guard lock(queueLock);
        batch = head;
        if (!batch) return;
        head = nullptr;
        tail = nullptr;
        for (Waiter* waiter = batch; waiter; waiter = waiter->next) {
            waiter->previous = nullptr;
            waiter->queued = false;
            waiter->refs.fetch_add(1, std::memory_order_relaxed);
        }
    }
    while (batch) {
        Waiter* next = batch->next;
        batch->next = nullptr;
        SignalWaiter(batch);
        batch = next;
    }
}

#else

void Condition::NotifyOne() {
    coarse->notify_one();
}

void Condition::NotifyAll() {
    coarse->notify_all();
}

#endif

bool Coarse() {
#ifdef _WIN32
    static const bool coarse = std::getenv("APS5_COARSE_TIMED_WAITS") != nullptr;
    return coarse;
#else
    return true;
#endif
}

std::uint64_t NowNanos() {
#ifdef _WIN32
    static const std::uint64_t frequency = [] {
        LARGE_INTEGER f{};
        QueryPerformanceFrequency(&f);
        return static_cast<std::uint64_t>(f.QuadPart);
    }();
    LARGE_INTEGER counter{};
    QueryPerformanceCounter(&counter);
    const std::uint64_t ticks = static_cast<std::uint64_t>(counter.QuadPart);
    // PERF-RT-189: Windows 10/11 invariant TSC QPC frequency is always 10 MHz (100 ns/tick);
    // avoid two 64-bit divisions per timestamp query.
    if (frequency == 10000000ULL) return ticks * 100ULL;
    return (ticks / frequency) * 1000000000ULL + (ticks % frequency) * 1000000000ULL / frequency;
#else
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<std::uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<std::uint64_t>(ts.tv_nsec);
#endif
}

std::uint64_t DeadlineNanos(std::uint64_t microseconds) {
    const std::uint64_t now = NowNanos();
    if (microseconds > (std::numeric_limits<std::uint64_t>::max() - now) / 1000ULL) return std::numeric_limits<std::uint64_t>::max();
    return now + microseconds * 1000ULL;
}

std::uint64_t RemainingMicros(std::uint64_t deadlineNanos) {
    const std::uint64_t now = NowNanos();
    return deadlineNanos > now ? (deadlineNanos - now) / 1000ULL : 0;
}

void SleepUntil(std::uint64_t deadlineNanos) {
#ifdef _WIN32
    std::uint64_t now = NowNanos();
    if (deadlineNanos > now + LEAD_NANOS) {
        thread_local HANDLE timer = CreateHighResolutionTimer();
        if (!TimerWait(timer, deadlineNanos - now - LEAD_NANOS)) Sleep(WholeMilliseconds(deadlineNanos - now - LEAD_NANOS));
        now = NowNanos();
    }
    while (now < deadlineNanos) {
        YieldProcessor();
        now = NowNanos();
    }
#else
    const std::uint64_t now = NowNanos();
    if (deadlineNanos > now) SleepNanos(deadlineNanos - now);
#endif
}

void PollSleepUntil(std::uint64_t deadlineNanos) {
#ifdef _WIN32
    const std::uint64_t now = NowNanos();
    if (deadlineNanos <= now) return;
    thread_local HANDLE timer = CreateHighResolutionTimer();
    if (!TimerWait(timer, deadlineNanos - now)) Sleep(WholeMilliseconds(deadlineNanos - now));
#else
    SleepUntil(deadlineNanos);
#endif
}

void SleepNanos(std::uint64_t nanos) {
    if (nanos == 0) return;
#ifdef _WIN32
    if (Coarse()) {
        SleepNanosCoarse(nanos);
        return;
    }
    if (nanos < YIELD_BELOW_NANOS) {
        SwitchToThread();
        return;
    }
    SleepUntil(NowNanos() + nanos);
#else
    struct timespec req{};
    req.tv_sec = static_cast<time_t>(nanos / 1000000000ULL);
    req.tv_nsec = static_cast<long>(nanos % 1000000000ULL);
    while (nanosleep(&req, &req) == -1 && errno == EINTR) {}
#endif
}

}  // namespace TimedWait
