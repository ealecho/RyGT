#include "../include/Pthread.hpp"
#include "../include/Rwlock.hpp"
#include "prx/libc/include/General.hpp"
#include "prx/libkernel/Time/include/TimedWait.hpp"
#include <chrono>
#include <cstdint>
#include <mutex>
#include <stdexcept>
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <intrin.h>
#endif

static constexpr int SCE_OK = 0;
static constexpr int SCE_KERNEL_ERROR_ENOMEM = 0x8002000C;
static constexpr int SCE_KERNEL_ERROR_EDEADLK = 0x8002000B;
static constexpr int SCE_KERNEL_ERROR_EBUSY = 0x80020010;
static constexpr int SCE_KERNEL_ERROR_ETIMEDOUT = 0x8002003C;

static PthreadRwlockPrivate* RequireRwlock(PthreadRwlock* rwlock, const char* funcName) {
    if (!rwlock || !*rwlock) throw std::runtime_error(std::string(funcName) + ": null rwlock");
    return *rwlock;
}

#ifdef _WIN32
static_assert(sizeof(SRWLOCK) == sizeof(void*), "SRWLOCK must match pointer storage");
static_assert(alignof(SRWLOCK) <= alignof(void*), "SRWLOCK alignment must fit pointer storage");

static SRWLOCK* Srw(PthreadRwlockPrivate* lock) noexcept {
    return reinterpret_cast<SRWLOCK*>(&lock->_srw);
}

static std::uint64_t CurrentRwlockOwnerId() noexcept {
#if defined(_M_X64) || defined(__x86_64__)
    return static_cast<std::uint64_t>(__readgsdword(0x48));
#else
    return static_cast<std::uint64_t>(GetCurrentThreadId());
#endif
}

static bool OwnsWrite(const PthreadRwlockPrivate* lock) noexcept {
    return lock->_writer.load(std::memory_order_acquire) == CurrentRwlockOwnerId();
}

template <typename TryAcquireFn>
static bool TimedAcquireSrw(PthreadRwlockPrivate* lock, KernelUseconds usec, TryAcquireFn tryAcquire) {
    if (tryAcquire()) return true;
    if (usec == 0) return false;
    const std::uint64_t deadline = TimedWait::DeadlineNanos(usec);
    lock->_timedWaiters.fetch_add(1, std::memory_order_acq_rel);
    bool acquired = false;
    {
        std::unique_lock guard(lock->_timedMutex);
        // Start with a 2 ms slice (well above TimedWait's 500 us LEAD_NANOS so WaitEventUntil
        // actually blocks on its waitable timer instead of busy-spinning) and back off up to
        // 64 ms. Normal unlocks wake immediately via _timedCv.NotifyAll(); the bounded slice
        // only covers the rare window where an unlocker observed _timedWaiters == 0 just before
        // fetch_add(1).
        std::uint64_t sliceNs = 2000000ULL;
        constexpr std::uint64_t kMaxWaitSliceNs = 64000000ULL;
        for (;;) {
            if (tryAcquire()) {
                acquired = true;
                break;
            }
            const std::uint64_t now = TimedWait::NowNanos();
            if (now >= deadline) {
                acquired = tryAcquire();
                break;
            }
            const std::uint64_t stepDeadline = (deadline - now > sliceNs) ? (now + sliceNs) : deadline;
            lock->_timedCv.WaitUntil(guard, stepDeadline);
            if (sliceNs < kMaxWaitSliceNs) {
                sliceNs = (sliceNs * 2ULL < kMaxWaitSliceNs) ? (sliceNs * 2ULL) : kMaxWaitSliceNs;
            }
        }
    }
    lock->_timedWaiters.fetch_sub(1, std::memory_order_release);
    return acquired;
}
#else
static bool OwnsWrite(const PthreadRwlockPrivate* lock) {
    return lock->_writer.load(std::memory_order_acquire) == std::this_thread::get_id();
}
#endif

extern "C" {

int APS5_VABI scePthreadRwlockDestroy(PthreadRwlock* rwlock) {
    auto* lock = RequireRwlock(rwlock, __func__);
#ifdef _WIN32
    // Synchronize with any in-flight Unlock that observed _timedWaiters != 0 before releasing the
    // SRWLOCK and is still calling _timedCv.NotifyAll() under _timedMutex.
    {
        std::lock_guard guard(lock->_timedMutex);
    }
#endif
    delete lock;
    *rwlock = nullptr;
    return SCE_OK;
}

int APS5_VABI scePthreadRwlockInit(PthreadRwlock* rwlock, const PthreadRwlockattr* attr, const char* name) {
    (void)attr;
    (void)name;
    if (!rwlock) throw std::runtime_error("scePthreadRwlockInit: null rwlock");
    auto* p = new (std::nothrow) PthreadRwlockPrivate();
    if (!p) return SCE_KERNEL_ERROR_ENOMEM;
#ifdef _WIN32
    InitializeSRWLock(Srw(p));
#endif
    *rwlock = p;
    return SCE_OK;
}

int APS5_VABI scePthreadRwlockRdlock(PthreadRwlock* rwlock) {
    auto* lock = RequireRwlock(rwlock, __func__);
    if (OwnsWrite(lock)) return SCE_KERNEL_ERROR_EDEADLK;
#ifdef _WIN32
    AcquireSRWLockShared(Srw(lock));
#else
    lock->_lock.lock_shared();
#endif
    return SCE_OK;
}

int APS5_VABI scePthreadRwlockTryrdlock(PthreadRwlock* rwlock) {
    auto* lock = RequireRwlock(rwlock, __func__);
#ifdef _WIN32
    return TryAcquireSRWLockShared(Srw(lock)) ? SCE_OK : SCE_KERNEL_ERROR_EBUSY;
#else
    return lock->_lock.try_lock_shared() ? SCE_OK : SCE_KERNEL_ERROR_EBUSY;
#endif
}

int APS5_VABI scePthreadRwlockTimedrdlock(PthreadRwlock* rwlock, KernelUseconds usec) {
    auto* lock = RequireRwlock(rwlock, __func__);
    if (OwnsWrite(lock)) return SCE_KERNEL_ERROR_EDEADLK;
#ifdef _WIN32
    const bool locked = TimedAcquireSrw(lock, usec, [&] { return TryAcquireSRWLockShared(Srw(lock)) != 0; });
#else
    const bool locked = TimedWait::AcquireUntil(TimedWait::DeadlineNanos(usec), [&] { return lock->_lock.try_lock_shared(); }, [&](std::uint64_t micros) { return lock->_lock.try_lock_shared_for(std::chrono::microseconds(micros)); });
#endif
    return locked ? SCE_OK : SCE_KERNEL_ERROR_ETIMEDOUT;
}

int APS5_VABI scePthreadRwlockWrlock(PthreadRwlock* rwlock) {
    auto* lock = RequireRwlock(rwlock, __func__);
    if (OwnsWrite(lock)) return SCE_KERNEL_ERROR_EDEADLK;
#ifdef _WIN32
    AcquireSRWLockExclusive(Srw(lock));
    lock->_writer.store(CurrentRwlockOwnerId(), std::memory_order_release);
#else
    lock->_lock.lock();
    lock->_writer.store(std::this_thread::get_id(), std::memory_order_release);
#endif
    return SCE_OK;
}

int APS5_VABI scePthreadRwlockTrywrlock(PthreadRwlock* rwlock) {
    auto* lock = RequireRwlock(rwlock, __func__);
#ifdef _WIN32
    if (!TryAcquireSRWLockExclusive(Srw(lock))) return SCE_KERNEL_ERROR_EBUSY;
    lock->_writer.store(CurrentRwlockOwnerId(), std::memory_order_release);
#else
    if (!lock->_lock.try_lock()) return SCE_KERNEL_ERROR_EBUSY;
    lock->_writer.store(std::this_thread::get_id(), std::memory_order_release);
#endif
    return SCE_OK;
}

int APS5_VABI scePthreadRwlockTimedwrlock(PthreadRwlock* rwlock, KernelUseconds usec) {
    auto* lock = RequireRwlock(rwlock, __func__);
    if (OwnsWrite(lock)) return SCE_KERNEL_ERROR_EDEADLK;
#ifdef _WIN32
    const bool locked = TimedAcquireSrw(lock, usec, [&] { return TryAcquireSRWLockExclusive(Srw(lock)) != 0; });
    if (!locked) return SCE_KERNEL_ERROR_ETIMEDOUT;
    lock->_writer.store(CurrentRwlockOwnerId(), std::memory_order_release);
#else
    const bool locked = TimedWait::AcquireUntil(TimedWait::DeadlineNanos(usec), [&] { return lock->_lock.try_lock(); }, [&](std::uint64_t micros) { return lock->_lock.try_lock_for(std::chrono::microseconds(micros)); });
    if (!locked) return SCE_KERNEL_ERROR_ETIMEDOUT;
    lock->_writer.store(std::this_thread::get_id(), std::memory_order_release);
#endif
    return SCE_OK;
}

int APS5_VABI scePthreadRwlockUnlock(PthreadRwlock* rwlock) {
    auto* lock = RequireRwlock(rwlock, __func__);
#ifdef _WIN32
    const bool wasWriter = OwnsWrite(lock);
    if (wasWriter) {
        lock->_writer.store(0, std::memory_order_release);
    }
    if (lock->_timedWaiters.load(std::memory_order_acquire) != 0) {
        std::lock_guard guard(lock->_timedMutex);
        if (wasWriter) ReleaseSRWLockExclusive(Srw(lock));
        else ReleaseSRWLockShared(Srw(lock));
        lock->_timedCv.NotifyAll();
    } else {
        if (wasWriter) ReleaseSRWLockExclusive(Srw(lock));
        else ReleaseSRWLockShared(Srw(lock));
    }
#else
    if (OwnsWrite(lock)) {
        lock->_writer.store(std::thread::id{}, std::memory_order_release);
        lock->_lock.unlock();
    } else {
        lock->_lock.unlock_shared();
    }
#endif
    return SCE_OK;
}

int APS5_VABI scePthreadRwlockattrDestroy(PthreadRwlockattr* attr) {
    if (!attr || !*attr) throw std::runtime_error("scePthreadRwlockattrDestroy: null attr");
    delete *attr;
    *attr = nullptr;
    return SCE_OK;
}

int APS5_VABI scePthreadRwlockattrInit(PthreadRwlockattr* attr) {
    if (!attr) throw std::runtime_error("scePthreadRwlockattrInit: null attr");
    auto* p = new (std::nothrow) PthreadRwlockattrPrivate{0};
    if (!p) return SCE_KERNEL_ERROR_ENOMEM;
    *attr = p;
    return SCE_OK;
}

int APS5_VABI scePthreadRwlockattrSettype(PthreadRwlockattr* attr, int type) {
    if (!attr || !*attr) throw std::runtime_error("scePthreadRwlockattrSettype: null attr");
    (*attr)->type = type;
    return SCE_OK;
}

}
