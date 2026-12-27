#ifndef CORE_LIBS_PRX_LIBSCEPAD_SRC_COREBOOSTTRACKER_HPP
#define CORE_LIBS_PRX_LIBSCEPAD_SRC_COREBOOSTTRACKER_HPP

#include <cstdint>
#include <unordered_map>
#include <unordered_set>

// PERF-RT-180: tracks per-process thread IDs inspected by CoreBoost so named non-busy threads and
// persistently unnamed OS/driver threads are not reopened and queried every second, while exited
// thread IDs are pruned and settled entries are periodically revalidated (with thread creation-time
// identity checks) to catch OS TID reuse between polls and dynamic scePthreadRename changes.
class CoreBoostTracker {
public:
    static constexpr std::uint8_t kMaxUnnamedProbes = 3;
    static constexpr std::uint32_t kRevalidateIntervalPolls = 10;

    struct Entry {
        std::uint64_t creationTime = 0;
        std::uint32_t lastCheckedPoll = 0;
        std::uint8_t unnamedProbes = 0;
        bool boosted = false;
        bool settled = false;
    };

    bool ShouldProbe(std::uint32_t tid, std::uint32_t poll) const {
        const auto it = m_state.find(tid);
        if (it == m_state.end() || !it->second.settled) {
            return true;
        }
        return (poll - it->second.lastCheckedPoll) >= kRevalidateIntervalPolls;
    }

    // Returns true if this TID had never been seen in a previous snapshot.
    bool NoteSeen(std::uint32_t tid) const {
        return m_state.find(tid) == m_state.end();
    }

    // Returns true when affinity/priority still need to be applied (never boosted, or the TID was
    // reused by a thread with a different creation time).
    bool ShouldApplyBoost(std::uint32_t tid, std::uint64_t creationTime) const {
        const auto it = m_state.find(tid);
        if (it == m_state.end() || !it->second.boosted) {
            return true;
        }
        if (creationTime == 0 || it->second.creationTime == 0) {
            return false;
        }
        return it->second.creationTime != creationTime;
    }

    void MarkBoosted(std::uint32_t tid, std::uint64_t creationTime, std::uint32_t poll) {
        auto& entry = m_state[tid];
        entry.creationTime = creationTime;
        entry.lastCheckedPoll = poll;
        entry.unnamedProbes = 0;
        entry.boosted = true;
        entry.settled = true;
    }

    void MarkNamedNonBusy(std::uint32_t tid, std::uint64_t creationTime, std::uint32_t poll) {
        auto& entry = m_state[tid];
        entry.creationTime = creationTime;
        entry.lastCheckedPoll = poll;
        entry.unnamedProbes = 0;
        entry.boosted = false;
        entry.settled = true;
    }

    // Advance the unnamed probe budget only after successfully observing an empty description.
    void MarkUnnamed(std::uint32_t tid, std::uint64_t creationTime, std::uint32_t poll) {
        auto& entry = m_state[tid];
        if (entry.creationTime != 0 && creationTime != 0 && entry.creationTime != creationTime) {
            entry = Entry{};
        }
        entry.creationTime = creationTime;
        entry.lastCheckedPoll = poll;
        entry.boosted = false;
        if (entry.unnamedProbes < kMaxUnnamedProbes) {
            ++entry.unnamedProbes;
        }
        entry.settled = (entry.unnamedProbes >= kMaxUnnamedProbes);
    }

    // Keep transient OpenThread / GetThreadDescription failures retryable without exhausting the
    // unnamed probe budget.
    void MarkInspectionFailed(std::uint32_t tid, std::uint32_t poll) {
        auto& entry = m_state[tid];
        entry.lastCheckedPoll = poll;
        entry.settled = false;
    }

    std::size_t PruneExited(const std::unordered_set<std::uint32_t>& liveTids) {
        std::size_t removed = 0;
        for (auto it = m_state.begin(); it != m_state.end();) {
            if (liveTids.find(it->first) == liveTids.end()) {
                it = m_state.erase(it);
                ++removed;
            } else {
                ++it;
            }
        }
        return removed;
    }

    std::size_t TrackedCount() const { return m_state.size(); }

private:
    std::unordered_map<std::uint32_t, Entry> m_state;
};

#endif
