// PERF-RT-182: unit tests for lock-free ApplicationHeap callback dispatch, idempotent
// re-registration, realign fallback, and concurrent multi-threaded allocations.
#include "prx/libc/include/ApplicationHeap.hpp"
#include "prx/libc/include/GuestHeap.hpp"
#include "prx/libc/include/general/VabiMacros.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {

int failures = 0;

void Expect(bool cond, const char* expr, int line) {
    if (cond) return;
    std::printf("FAIL line %d: %s\n", line, expr);
    ++failures;
}

#define CHECK(cond) Expect((cond), #cond, __LINE__)

std::atomic<std::uint64_t> g_allocCalls{0};
std::atomic<std::uint64_t> g_freeCalls{0};
std::atomic<std::uint64_t> g_realignCalls{0};

void* APS5_VABI TestAlloc(std::size_t bytes) {
    g_allocCalls.fetch_add(1, std::memory_order_relaxed);
    return std::malloc(bytes == 0 ? 1 : bytes);
}

void APS5_VABI TestFree(void* ptr) {
    g_freeCalls.fetch_add(1, std::memory_order_relaxed);
    std::free(ptr);
}

void* APS5_VABI TestCalloc(std::size_t count, std::size_t bytes) {
    g_allocCalls.fetch_add(1, std::memory_order_relaxed);
    return std::calloc(count == 0 ? 1 : count, bytes == 0 ? 1 : bytes);
}

void* APS5_VABI TestRealloc(void* ptr, std::size_t bytes) {
    g_allocCalls.fetch_add(1, std::memory_order_relaxed);
    return std::realloc(ptr, bytes == 0 ? 1 : bytes);
}

void* APS5_VABI TestAlign(std::size_t alignment, std::size_t bytes) {
    g_allocCalls.fetch_add(1, std::memory_order_relaxed);
    const std::size_t allocSize = bytes + alignment + sizeof(void*);
    auto* raw = static_cast<std::uint8_t*>(std::malloc(allocSize));
    if (!raw) return nullptr;
    const auto aligned = (reinterpret_cast<std::uintptr_t>(raw) + sizeof(void*) + alignment - 1) & ~(alignment - 1);
    reinterpret_cast<void**>(aligned)[-1] = raw;
    return reinterpret_cast<void*>(aligned);
}

void* APS5_VABI TestRealign(void* ptr, std::size_t bytes, std::size_t alignment) {
    g_realignCalls.fetch_add(1, std::memory_order_relaxed);
    (void)ptr;
    return TestAlign(alignment, bytes);
}

int APS5_VABI TestPosixAlign(void** out, std::size_t alignment, std::size_t bytes) {
    void* p = TestAlign(alignment, bytes);
    if (!p) return 12;
    *out = p;
    return 0;
}

}  // namespace

namespace GuestHeap {
void* GuestHeapAllocate_nid_postfix(std::size_t bytes) { return std::malloc(bytes == 0 ? 1 : bytes); }
void GuestHeapFree_nid_postfix(void* ptr) { std::free(ptr); }
void* GuestHeapReallocate_nid_postfix(void* ptr, std::size_t bytes) { return std::realloc(ptr, bytes == 0 ? 1 : bytes); }
void* GuestHeapAlign_nid_postfix(std::size_t alignment, std::size_t bytes) { return TestAlign(alignment, bytes); }
void* GuestHeapRealign_nid_postfix(void* ptr, std::size_t bytes, std::size_t alignment) { return TestRealign(ptr, bytes, alignment); }
}  // namespace GuestHeap

int main() {
    // Before registration, allocation must fail cleanly.
    bool threwBeforeRegister = false;
    try {
        (void)ApplicationHeapAllocate_nid_no_patch(64);
    } catch (const std::runtime_error&) {
        threwBeforeRegister = true;
    }
    CHECK(threwBeforeRegister);

    std::array<void*, 10> api{};
    api[0] = reinterpret_cast<void*>(&TestAlloc);
    api[1] = reinterpret_cast<void*>(&TestFree);
    api[2] = reinterpret_cast<void*>(&TestCalloc);
    api[3] = reinterpret_cast<void*>(&TestRealloc);
    api[4] = reinterpret_cast<void*>(&TestAlign);
    api[5] = nullptr;
    api[6] = reinterpret_cast<void*>(&TestPosixAlign);

    // Incomplete custom table (missing slot 5) must throw std::invalid_argument.
    bool threwOnIncomplete = false;
    try {
        ApplicationHeapRegister_nid_no_patch(api.data());
    } catch (const std::invalid_argument&) {
        threwOnIncomplete = true;
    }
    CHECK(threwOnIncomplete);

    api[5] = reinterpret_cast<void*>(&TestRealign);
    ApplicationHeapRegister_nid_no_patch(api.data());
    // Idempotent re-registration with identical table must succeed without mutating heapApi.
    ApplicationHeapRegister_nid_no_patch(api.data());

    // Replacing with a different table must throw.
    auto badApi = api;
    badApi[5] = reinterpret_cast<void*>(&TestAlloc);
    bool threwOnReplace = false;
    try {
        ApplicationHeapRegister_nid_no_patch(badApi.data());
    } catch (const std::runtime_error&) {
        threwOnReplace = true;
    }
    CHECK(threwOnReplace);

    // Concurrent multi-threaded allocate/realloc/calloc/free hammering lock-free fast path.
    constexpr int kThreads = 4;
    constexpr int kIters = 4000;
    std::vector<std::thread> workers;
    for (int t = 0; t < kThreads; ++t) {
        workers.emplace_back([] {
            for (int i = 0; i < kIters; ++i) {
                void* p = ApplicationHeapAllocate_nid_no_patch(64);
                std::memset(p, 0xAB, 64);
                p = ApplicationHeapReallocate_nid_no_patch(p, 128);
                ApplicationHeapFree_nid_no_patch(p);
                void* c = ApplicationHeapCalloc_nid_no_patch(4, 16);
                ApplicationHeapFree_nid_no_patch(c);
            }
        });
    }
    for (auto& w : workers) w.join();
    CHECK(g_allocCalls.load() == static_cast<std::uint64_t>(kThreads) * kIters * 3);
    CHECK(g_freeCalls.load() == static_cast<std::uint64_t>(kThreads) * kIters * 2);

    // Exercise custom realign on the lock-free fast path.
    void* realigned = ApplicationHeapRealign_nid_no_patch(nullptr, 64, 64);
    CHECK(realigned != nullptr);
    CHECK((reinterpret_cast<std::uintptr_t>(realigned) % 64) == 0);
    CHECK(g_realignCalls.load() == 1);
    std::free(reinterpret_cast<void**>(realigned)[-1]);

    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    return 0;
}
