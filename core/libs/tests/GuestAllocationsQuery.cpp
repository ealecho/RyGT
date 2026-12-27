// PERF-RT-179: unit tests for O(log N) GuestAllocationsQuery_nid_postfix covering exact matches,
// split PROT_NONE/readable allocations, holes within an allocation, findNext ordering, and
// confirming queries never pin allocations or bump shared_ptr use_count.
#include "prx/libc/include/GuestAllocations.hpp"

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <thread>

namespace {

int failures = 0;

void Expect(bool cond, const char* expr, int line) {
    if (cond) return;
    std::printf("FAIL line %d: %s\n", line, expr);
    ++failures;
}

#define CHECK(cond) Expect((cond), #cond, __LINE__)

void TestBasicAndFindNext() {
    constexpr std::uintptr_t baseA = 0x10000000ull;
    constexpr std::uintptr_t baseB = 0x10040000ull;
    constexpr std::uintptr_t baseC = 0x10080000ull;
    {
        GuestAllocations::Mutation m;
        m.Add(reinterpret_cast<void*>(baseA), 0x20000, true, true);
        m.Add(reinterpret_cast<void*>(baseB), 0x10000, false, false);  // unreadable
        m.Add(reinterpret_cast<void*>(baseC), 0x30000, true, false);
    }

    GuestAllocations::Range out{};
    // Exact interior lookup.
    CHECK(GuestAllocations::GuestAllocationsQuery_nid_postfix(baseA + 0x1234, false, &out));
    CHECK(out.allocationAddress == baseA);
    CHECK(out.allocationBytes == 0x20000);
    CHECK(out.readable && out.writable);

    // Unreadable allocation is skipped; findNext advances past baseB to baseC.
    CHECK(!GuestAllocations::GuestAllocationsQuery_nid_postfix(baseB + 0x100, false, &out));
    CHECK(GuestAllocations::GuestAllocationsQuery_nid_postfix(baseB + 0x100, true, &out));
    CHECK(out.allocationAddress == baseC);
    CHECK(out.allocationBytes == 0x30000);
    CHECK(out.readable && !out.writable);

    // Address in gap before baseA with findNext returns baseA.
    CHECK(GuestAllocations::GuestAllocationsQuery_nid_postfix(baseA - 0x1000, true, &out));
    CHECK(out.allocationAddress == baseA);

    // Past all allocations returns false even with findNext.
    CHECK(!GuestAllocations::GuestAllocationsQuery_nid_postfix(baseC + 0x30000, true, &out));

    // Null output pointer safely returns false.
    CHECK(!GuestAllocations::GuestAllocationsQuery_nid_postfix(baseA, true, nullptr));

    {
        GuestAllocations::Mutation m;
        m.Remove(reinterpret_cast<void*>(baseA));
        m.Remove(reinterpret_cast<void*>(baseB));
        m.Remove(reinterpret_cast<void*>(baseC));
    }
}

void TestSplitAndHoleAllocations() {
    constexpr std::uintptr_t base = 0x20000000ull;
    constexpr std::size_t total = 0x30000;
    {
        GuestAllocations::Mutation m;
        m.Add(reinterpret_cast<void*>(base), total, true, true);
        // Protect first page PROT_NONE, leaving [base+0x10000, base+0x30000) readable.
        m.Protect(reinterpret_cast<void*>(base), 0x10000, false, false, [] {});
    }

    GuestAllocations::Range out{};
    // Query inside the PROT_NONE prefix still resolves to the readable sibling of the allocation.
    CHECK(GuestAllocations::GuestAllocationsQuery_nid_postfix(base + 0x2000, false, &out));
    CHECK(out.allocationAddress == base);
    CHECK(out.allocationBytes == total);
    CHECK(out.readable);

    // Unmap the middle 0x10000 chunk, creating a hole inside [base, base+0x30000).
    {
        GuestAllocations::Mutation m;
        m.Unmap(reinterpret_cast<void*>(base + 0x10000), 0x10000,
                [](const void*, std::size_t, const void*, bool) {});
    }

    // Query inside the hole still resolves to the remaining readable tail of the same allocation.
    CHECK(GuestAllocations::GuestAllocationsQuery_nid_postfix(base + 0x15000, false, &out));
    CHECK(out.allocationAddress == base);
    CHECK(out.allocationBytes == total);
    CHECK(out.readable);

    // Verify RequireUnpinned passes immediately (queries never bump shared_ptr use_count).
    {
        GuestAllocations::Mutation m;
        m.RequireUnpinned(reinterpret_cast<void*>(base), total);
        m.Unmap(reinterpret_cast<void*>(base), 0x10000,
                [](const void*, std::size_t, const void*, bool) {});
        m.Unmap(reinterpret_cast<void*>(base + 0x20000), 0x10000,
                [](const void*, std::size_t, const void*, bool) {});
    }
}

void TestFirstReadableSiblingProtection() {
    constexpr std::uintptr_t base = 0x30000000ull;
    constexpr std::size_t total = 0x40000;
    {
        GuestAllocations::Mutation m;
        m.Add(reinterpret_cast<void*>(base), total, true, true);
        // RW prefix [0, 0x10000), RO middle [0x10000, 0x20000), hole [0x20000, 0x30000), RW tail.
        m.Protect(reinterpret_cast<void*>(base + 0x10000), 0x10000, true, false, [] {});
        m.Unmap(reinterpret_cast<void*>(base + 0x20000), 0x10000,
                [](const void*, std::size_t, const void*, bool) {});
    }

    GuestAllocations::Range out{};
    // Query inside the hole must select the lowest-key readable sibling (RW prefix), not the RO predecessor.
    CHECK(GuestAllocations::GuestAllocationsQuery_nid_postfix(base + 0x25000, false, &out));
    CHECK(out.allocationAddress == base);
    CHECK(out.address == base);
    CHECK(out.readable && out.writable);

    {
        GuestAllocations::Mutation m;
        m.Unmap(reinterpret_cast<void*>(base), 0x20000,
                [](const void*, std::size_t, const void*, bool) {});
        m.Unmap(reinterpret_cast<void*>(base + 0x30000), 0x10000,
                [](const void*, std::size_t, const void*, bool) {});
    }
}

void TestHoleReusePreservesCoveringAndFindNext() {
    // Covering lookup after an unreadable fixed mapping reuses an unmapped hole.
    {
        constexpr std::uintptr_t base = 0x40000000ull;
        constexpr std::size_t total = 0x40000;
        {
            GuestAllocations::Mutation m;
            m.Add(reinterpret_cast<void*>(base), total, true, true);
            m.Unmap(reinterpret_cast<void*>(base + 0x10000), 0x20000,
                    [](const void*, std::size_t, const void*, bool) {});
            m.Protect(reinterpret_cast<void*>(base + 0x30000), 0x10000, false, false, [] {});
            // Place unreadable allocation B inside A's unmapped hole.
            m.Add(reinterpret_cast<void*>(base + 0x10000), 0x10000, false, false);
        }

        GuestAllocations::Range out{};
        CHECK(GuestAllocations::GuestAllocationsQuery_nid_postfix(base + 0x28000, false, &out));
        CHECK(out.allocationAddress == base);
        CHECK(out.allocationBytes == total);
        CHECK(out.address == base);
        CHECK(out.readable && out.writable);

        {
            GuestAllocations::Mutation m;
            m.Remove(reinterpret_cast<void*>(base + 0x10000));
            m.Unmap(reinterpret_cast<void*>(base), 0x10000,
                    [](const void*, std::size_t, const void*, bool) {});
            m.Unmap(reinterpret_cast<void*>(base + 0x30000), 0x10000,
                    [](const void*, std::size_t, const void*, bool) {});
        }
    }

    // findNext must still select the lowest allocationAddress even when an inner mapping sits before A's tail.
    {
        constexpr std::uintptr_t base = 0x50000000ull;
        constexpr std::size_t total = 0x40000;
        {
            GuestAllocations::Mutation m;
            m.Add(reinterpret_cast<void*>(base), total, true, true);
            m.Unmap(reinterpret_cast<void*>(base), 0x30000,
                    [](const void*, std::size_t, const void*, bool) {});
            m.Add(reinterpret_cast<void*>(base + 0x10000), 0x10000, true, false);
        }

        GuestAllocations::Range out{};
        CHECK(GuestAllocations::GuestAllocationsQuery_nid_postfix(base - 0x1000, true, &out));
        CHECK(out.allocationAddress == base);
        CHECK(out.allocationBytes == total);

        {
            GuestAllocations::Mutation m;
            m.Remove(reinterpret_cast<void*>(base + 0x10000));
            m.Unmap(reinterpret_cast<void*>(base + 0x30000), 0x10000,
                    [](const void*, std::size_t, const void*, bool) {});
        }
    }
}

void TestConcurrentQueryNeverPins() {
    constexpr std::uintptr_t base = 0x60000000ull;
    constexpr std::size_t total = 0x20000;
    {
        GuestAllocations::Mutation m;
        m.Add(reinterpret_cast<void*>(base), total, true, true);
    }

    // Acquire one baseline lease so we can observe shared_ptr::use_count() while queries run.
    auto baseline = GuestAllocations::GuestAllocationsAcquire_nid_postfix();
    CHECK(baseline.size() == 1);
    CHECK(baseline[0].use_count() == 2);

    std::atomic<bool> stop{false};
    std::atomic<std::uint64_t> queries{0};
    std::thread reader([&] {
        GuestAllocations::Range out{};
        while (!stop.load(std::memory_order_relaxed)) {
            GuestAllocations::GuestAllocationsQuery_nid_postfix(base + 0x1000, false, &out);
            queries.fetch_add(1, std::memory_order_relaxed);
        }
    });

    while (queries.load(std::memory_order_relaxed) < 200) {
        CHECK(baseline[0].use_count() == 2);
        std::this_thread::yield();
    }
    for (int i = 0; i < 5000; ++i) {
        CHECK(baseline[0].use_count() == 2);
    }
    stop.store(true, std::memory_order_relaxed);
    reader.join();
    CHECK(queries.load(std::memory_order_relaxed) >= 200);

    baseline.clear();
    {
        GuestAllocations::Mutation m;
        m.RequireUnpinned(reinterpret_cast<void*>(base), total);
        m.Remove(reinterpret_cast<void*>(base));
    }
}

}  // namespace

int main() {
    TestBasicAndFindNext();
    TestSplitAndHoleAllocations();
    TestFirstReadableSiblingProtection();
    TestHoleReusePreservesCoveringAndFindNext();
    TestConcurrentQueryNeverPins();
    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    return 0;
}
