// PERF-RT-179: unit tests for O(log N) GuestAllocationsQuery_nid_postfix covering exact matches,
// split PROT_NONE/readable allocations, holes within an allocation, findNext ordering, and
// confirming queries never pin allocations or bump shared_ptr use_count.
#include "prx/libc/include/GuestAllocations.hpp"

#include <cstdint>
#include <cstdio>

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

}  // namespace

int main() {
    TestBasicAndFindNext();
    TestSplitAndHoleAllocations();
    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    return 0;
}
