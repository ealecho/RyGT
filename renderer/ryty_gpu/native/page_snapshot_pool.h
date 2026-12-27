// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>

namespace Native {

using PageSnapshotData = std::array<std::uint8_t, 4096>;

namespace Detail {

// Lock-free, ABA-free, VEH-reentrant-safe pool of 4 KB page snapshot buffers.
// Fixed-size atomic slot array avoids heap lock contention (RtlAllocateHeap) inside the Windows
// VEH write-fault handler while bounding retained memory to kSlots * 4 KB (2 MB).
class PageSnapshotSlotPool {
public:
    static constexpr std::size_t kSlots = 512;
    static constexpr std::size_t kProbeCount = 16;

    PageSnapshotSlotPool() = default;

    ~PageSnapshotSlotPool() {
        alive.store(false, std::memory_order_release);
        for (auto& slot : slots) {
            delete slot.exchange(nullptr, std::memory_order_acq_rel);
        }
    }

    PageSnapshotData* Acquire() {
        if (alive.load(std::memory_order_acquire)) {
            std::size_t& cursor = ThreadCursor();
            const std::size_t start = cursor;
            for (std::size_t i = 0; i < kProbeCount; ++i) {
                const std::size_t idx = (start + i) & (kSlots - 1);
                auto& slot = slots[idx];
                if (slot.load(std::memory_order_relaxed) != nullptr) {
                    if (auto* page = slot.exchange(nullptr, std::memory_order_acquire)) {
                        cursor = idx;
                        return page;
                    }
                }
            }
            cursor = (start + kProbeCount) & (kSlots - 1);
        }
        return new PageSnapshotData();
    }

    void Release(PageSnapshotData* page) noexcept {
        if (!page) {
            return;
        }
        if (alive.load(std::memory_order_acquire)) {
            std::size_t& cursor = ThreadCursor();
            const std::size_t start = cursor;
            for (std::size_t i = 0; i < kProbeCount; ++i) {
                const std::size_t idx = (start + i) & (kSlots - 1);
                auto& slot = slots[idx];
                PageSnapshotData* expected = nullptr;
                if (slot.load(std::memory_order_relaxed) == nullptr &&
                    slot.compare_exchange_strong(expected, page, std::memory_order_release,
                                                 std::memory_order_relaxed)) {
                    // Re-check liveness in case destruction raced with our store.
                    if (!alive.load(std::memory_order_acquire)) {
                        if (auto* leaked = slot.exchange(nullptr, std::memory_order_acq_rel)) {
                            delete leaked;
                        }
                    } else {
                        cursor = idx;
                    }
                    return;
                }
            }
            cursor = (start + kProbeCount) & (kSlots - 1);
        }
        delete page;
    }

    static PageSnapshotSlotPool& Instance() {
        static PageSnapshotSlotPool pool;
        return pool;
    }

private:
    static std::size_t& ThreadCursor() noexcept {
        thread_local std::size_t cursor = [] {
            // Spread initial cursors across threads using a thread-local address hash.
            std::uintptr_t seed = reinterpret_cast<std::uintptr_t>(&cursor);
            seed ^= seed >> 16;
            return static_cast<std::size_t>(seed) & (kSlots - 1);
        }();
        return cursor;
    }

    std::atomic<bool> alive{true};
    std::array<std::atomic<PageSnapshotData*>, kSlots> slots{};
};

} // namespace Detail

struct PageSnapshotDeleter {
    void operator()(PageSnapshotData* page) const noexcept {
        Detail::PageSnapshotSlotPool::Instance().Release(page);
    }
};

using PageSnapshotPtr = std::unique_ptr<PageSnapshotData, PageSnapshotDeleter>;

inline PageSnapshotPtr AcquirePageSnapshot() {
    return PageSnapshotPtr(Detail::PageSnapshotSlotPool::Instance().Acquire());
}

} // namespace Native
