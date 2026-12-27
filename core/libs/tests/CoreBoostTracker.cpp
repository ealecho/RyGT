// PERF-RT-180: unit tests for CoreBoostTracker thread-ID caching, unnamed probe cutoff,
// inspection-failure retryability, periodic revalidation (renames & mid-poll TID reuse) and
// exited-TID pruning.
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

void TestNamedSettledAndRevalidatedForRename() {
    CoreBoostTracker tracker;
    CHECK(tracker.NoteSeen(100));
    CHECK(tracker.ShouldProbe(100, 0));
    tracker.MarkNamedNonBusy(100, 1000, 0);
    CHECK(!tracker.NoteSeen(100));
    // Normal steady polls skip the settled non-busy thread.
    CHECK(!tracker.ShouldProbe(100, 1));
    CHECK(!tracker.ShouldProbe(100, CoreBoostTracker::kRevalidateIntervalPolls - 1));
    // Revalidation interval probes it again so a dynamic scePthreadRename to Job#0 is caught.
    CHECK(tracker.ShouldProbe(100, CoreBoostTracker::kRevalidateIntervalPolls));
    CHECK(tracker.ShouldApplyBoost(100, 1000));
    tracker.MarkBoosted(100, 1000, CoreBoostTracker::kRevalidateIntervalPolls);
    CHECK(!tracker.ShouldProbe(100, CoreBoostTracker::kRevalidateIntervalPolls + 1));
}

void TestBetweenPollTidReuseDetectedByCreationTime() {
    CoreBoostTracker tracker;
    constexpr std::uint32_t tid = 150;
    tracker.MarkBoosted(tid, 5000, 0);
    // Same thread generation on revalidation: no redundant boost.
    CHECK(tracker.ShouldProbe(tid, CoreBoostTracker::kRevalidateIntervalPolls));
    CHECK(!tracker.ShouldApplyBoost(tid, 5000));
    // Thread exited and OS reused TID between polls with a newer creation time: must re-boost.
    CHECK(tracker.ShouldApplyBoost(tid, 9000));
    tracker.MarkBoosted(tid, 9000, CoreBoostTracker::kRevalidateIntervalPolls);
    CHECK(!tracker.ShouldApplyBoost(tid, 9000));
}

void TestUnnamedRetriesThenSettles() {
    CoreBoostTracker tracker;
    constexpr std::uint32_t tid = 200;
    CHECK(tracker.ShouldProbe(tid, 0));
    tracker.MarkUnnamed(tid, 2000, 0);
    CHECK(tracker.ShouldProbe(tid, 1));
    tracker.MarkUnnamed(tid, 2000, 1);
    CHECK(tracker.ShouldProbe(tid, 2));
    tracker.MarkUnnamed(tid, 2000, 2);
    // After kMaxUnnamedProbes (3) unnamed checks, stop polling until revalidation.
    CHECK(!tracker.ShouldProbe(tid, 3));
    CHECK(tracker.ShouldProbe(tid, 2 + CoreBoostTracker::kRevalidateIntervalPolls));

    // If TID 200 is reused by a thread with a new creation time, unnamed budget resets cleanly.
    tracker.MarkUnnamed(tid, 2500, 2 + CoreBoostTracker::kRevalidateIntervalPolls);
    CHECK(tracker.ShouldProbe(tid, 3 + CoreBoostTracker::kRevalidateIntervalPolls));

    // A thread that gets named on poll 2 settles immediately.
    constexpr std::uint32_t lateNamed = 201;
    tracker.MarkUnnamed(lateNamed, 2100, 0);
    CHECK(tracker.ShouldProbe(lateNamed, 1));
    tracker.MarkNamedNonBusy(lateNamed, 2100, 1);
    CHECK(!tracker.ShouldProbe(lateNamed, 2));
}

void TestInspectionFailuresStayRetryable() {
    CoreBoostTracker tracker;
    constexpr std::uint32_t tid = 250;
    for (std::uint32_t poll = 0; poll < 10; ++poll) {
        CHECK(tracker.ShouldProbe(tid, poll));
        tracker.MarkInspectionFailed(tid, poll);
    }
    // Still retryable after 10 transient failures, and unnamed probe budget was never consumed.
    CHECK(tracker.ShouldProbe(tid, 10));
    tracker.MarkUnnamed(tid, 3000, 10);
    CHECK(tracker.ShouldProbe(tid, 11));
}

void TestExitedTidPrunedForReuse() {
    CoreBoostTracker tracker;
    tracker.MarkNamedNonBusy(300, 3000, 0);
    tracker.MarkNamedNonBusy(301, 3100, 0);
    CHECK(!tracker.ShouldProbe(300, 1));
    CHECK(!tracker.ShouldProbe(301, 1));

    // TID 300 exits; only 301 remains live.
    const std::unordered_set<std::uint32_t> live{301};
    CHECK(tracker.PruneExited(live) == 1);
    CHECK(tracker.TrackedCount() == 1);
    // If Windows reuses TID 300 for a new busy thread, it must be probed again immediately.
    CHECK(tracker.NoteSeen(300));
    CHECK(tracker.ShouldProbe(300, 2));
    CHECK(!tracker.ShouldProbe(301, 2));
}

}  // namespace

int main() {
    TestNamedSettledAndRevalidatedForRename();
    TestBetweenPollTidReuseDetectedByCreationTime();
    TestUnnamedRetriesThenSettles();
    TestInspectionFailuresStayRetryable();
    TestExitedTidPrunedForReuse();
    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    return 0;
}
