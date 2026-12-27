// PERF-RT-180: unit tests for CoreBoostTracker thread-ID caching, unnamed probe cutoff and
// exited-TID pruning (preventing stale entries on OS TID reuse).
#include "prx/libScePad/src/CoreBoostTracker.hpp"

#include <cstdint>
#include <cstdio>
#include <unordered_set>

namespace {

int failures = 0;

void Expect(bool cond, const char* expr, int line) {
    if (cond) return;
    std::printf("FAIL line %d: %s\n", line, expr);
    ++failures;
}

#define CHECK(cond) Expect((cond), #cond, __LINE__)

void TestNamedSettledImmediately() {
    CoreBoostTracker tracker;
    CHECK(tracker.NoteSeen(100));
    CHECK(tracker.ShouldProbe(100));
    tracker.MarkSettled(100);
    CHECK(!tracker.NoteSeen(100));
    CHECK(!tracker.ShouldProbe(100));
}

void TestUnnamedRetriesThenSettles() {
    CoreBoostTracker tracker;
    constexpr std::uint32_t tid = 200;
    CHECK(tracker.ShouldProbe(tid));
    tracker.MarkUnnamed(tid);
    CHECK(tracker.ShouldProbe(tid));
    tracker.MarkUnnamed(tid);
    CHECK(tracker.ShouldProbe(tid));
    tracker.MarkUnnamed(tid);
    // After kMaxUnnamedProbes (3) unnamed checks, stop polling this thread.
    CHECK(!tracker.ShouldProbe(tid));

    // A thread that gets named on poll 2 settles immediately.
    constexpr std::uint32_t lateNamed = 201;
    tracker.MarkUnnamed(lateNamed);
    CHECK(tracker.ShouldProbe(lateNamed));
    tracker.MarkSettled(lateNamed);
    CHECK(!tracker.ShouldProbe(lateNamed));
}

void TestExitedTidPrunedForReuse() {
    CoreBoostTracker tracker;
    tracker.MarkSettled(300);
    tracker.MarkSettled(301);
    CHECK(!tracker.ShouldProbe(300));
    CHECK(!tracker.ShouldProbe(301));

    // TID 300 exits; only 301 remains live.
    const std::unordered_set<std::uint32_t> live{301};
    CHECK(tracker.PruneExited(live) == 1);
    CHECK(tracker.TrackedCount() == 1);
    // If Windows reuses TID 300 for a new busy thread, it must be probed again.
    CHECK(tracker.NoteSeen(300));
    CHECK(tracker.ShouldProbe(300));
    CHECK(!tracker.ShouldProbe(301));
}

}  // namespace

int main() {
    TestNamedSettledImmediately();
    TestUnnamedRetriesThenSettles();
    TestExitedTidPrunedForReuse();
    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    return 0;
}
