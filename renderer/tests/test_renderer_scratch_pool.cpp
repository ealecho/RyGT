// SPDX-License-Identifier: GPL-2.0-or-later
// PERF-SGT-524: unit tests for RetiredSnapshotPool custom limits, PoolSizeClass rounding,
// and lock-free PageSnapshotPool reuse under concurrent VEH-like stress.
#include "ryty_gpu/native/page_snapshot_pool.h"
#include "ryty_gpu/native/retired_snapshot_pool.h"

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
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

struct DummyBuffer {
    explicit DummyBuffer(std::uint64_t bytes) : size(bytes) {}
    std::uint64_t Size() const { return size; }
    std::uint64_t size = 0;
};

void TestPoolSizeClass() {
    constexpr std::uint64_t k4KB = 4096;
    constexpr std::uint64_t k64KB = 65536;
    constexpr std::uint64_t k32MB = 32ull * 1024 * 1024;

    CHECK(Native::PoolSizeClass(0, k4KB, k32MB) == 0);
    CHECK(Native::PoolSizeClass(1, k4KB, k32MB) == k4KB);
    CHECK(Native::PoolSizeClass(4096, k4KB, k32MB) == k4KB);
    CHECK(Native::PoolSizeClass(4097, k4KB, k32MB) == 8192);
    CHECK(Native::PoolSizeClass(50000, k64KB, k32MB) == k64KB);
    CHECK(Native::PoolSizeClass(65537, k64KB, k32MB) == 131072);
    CHECK(Native::PoolSizeClass(k32MB, k64KB, k32MB) == k32MB);
    // Oversized full-map copy (>32 MB) must bypass pooling instead of bloating to 64 MB.
    CHECK(Native::PoolSizeClass(52ull * 1024 * 1024, k64KB, k32MB) == 0);
    CHECK(Native::PoolSizeClass(UINT64_MAX, k64KB, k32MB) == 0);
}

void TestRetiredPoolLimitAndTicks() {
    Native::RetiredSnapshotPool<DummyBuffer, 128 * 1024> pool;
    auto a = std::make_unique<DummyBuffer>(64 * 1024);
    auto b = std::make_unique<DummyBuffer>(64 * 1024);
    auto c = std::make_unique<DummyBuffer>(64 * 1024);

    CHECK(pool.Retire(a, 10));
    CHECK(!a);
    CHECK(pool.Retire(b, 20));
    CHECK(!b);
    // Third 64 KB buffer exceeds the 128 KB pool limit when nothing is completed yet; caller keeps ownership.
    CHECK(!pool.Retire(c, 25, 9));
    CHECK(c != nullptr);
    CHECK(pool.RetainedBytes() == 128 * 1024);

    // Once tick 10 completes, retiring a new size class (32 KB) evicts the oldest
    // completed buffer (tick 10) while preserving in-flight tick 20.
    auto d = std::make_unique<DummyBuffer>(32 * 1024);
    const DummyBuffer* d_raw = d.get();
    CHECK(pool.Retire(d, 30, 10));
    CHECK(!d);
    CHECK(pool.RetainedBytes() == 96 * 1024);
    CHECK(pool.Take(64 * 1024, 10) == nullptr); // tick-10 64 KB buffer was evicted
    CHECK(pool.Take(32 * 1024, 29) == nullptr); // tick-30 buffer is still in-flight
    auto taken_d = pool.Take(32 * 1024, 30);
    CHECK(taken_d.get() == d_raw);
    CHECK(pool.RetainedBytes() == 64 * 1024);

    // TrimCompleted frees only completed entries and never drops in-flight buffers.
    auto e = std::make_unique<DummyBuffer>(32 * 1024);
    CHECK(pool.Retire(e, 40, 20));
    CHECK(pool.TrimCompleted(25) == 64 * 1024); // frees tick-20 buffer, keeps tick-40
    CHECK(pool.RetainedBytes() == 32 * 1024);
    CHECK(pool.TrimCompleted(40) == 32 * 1024);
    CHECK(pool.Empty());
    CHECK(pool.RetainedBytes() == 0);
}

void TestPageSnapshotPoolReuseAndConcurrency() {
    // Immediate single-thread reuse returns the warm cached page.
    Native::PageSnapshotData* first_ptr = nullptr;
    {
        auto p = Native::AcquirePageSnapshot();
        CHECK(p != nullptr);
        first_ptr = p.get();
        (*p)[0] = 0x5A;
    }
    {
        auto p2 = Native::AcquirePageSnapshot();
        CHECK(p2.get() == first_ptr);
    }

    // Exceeding pool capacity (>512 live pages) must not crash or leak.
    {
        std::vector<Native::PageSnapshotPtr> live;
        live.reserve(600);
        for (int i = 0; i < 600; ++i) {
            auto p = Native::AcquirePageSnapshot();
            CHECK(p != nullptr);
            (*p)[0] = static_cast<std::uint8_t>(i & 0xFF);
            live.push_back(std::move(p));
        }
    }

    // Multi-threaded concurrent acquire/write/verify/release stress test.
    std::atomic<int> ok_threads{0};
    std::vector<std::thread> threads;
    for (int t = 0; t < 4; ++t) {
        threads.emplace_back([t, &ok_threads] {
            const auto tag = static_cast<std::uint8_t>(0x10 + t);
            for (int iter = 0; iter < 5000; ++iter) {
                auto p = Native::AcquirePageSnapshot();
                if (!p) return;
                std::memset(p->data(), tag, p->size());
                if ((*p)[0] != tag || (*p)[4095] != tag) return;
            }
            ok_threads.fetch_add(1, std::memory_order_relaxed);
        });
    }
    for (auto& th : threads) th.join();
    CHECK(ok_threads.load() == 4);
}

} // namespace

int main() {
    TestPoolSizeClass();
    TestRetiredPoolLimitAndTicks();
    TestPageSnapshotPoolReuseAndConcurrency();
    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    return 0;
}
