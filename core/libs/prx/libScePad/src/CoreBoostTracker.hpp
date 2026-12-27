#ifndef CORE_LIBS_PRX_LIBSCEPAD_SRC_COREBOOSTTRACKER_HPP
#define CORE_LIBS_PRX_LIBSCEPAD_SRC_COREBOOSTTRACKER_HPP

#include <cstdint>
#include <unordered_map>
#include <unordered_set>

// PERF-RT-180: tracks per-process thread IDs inspected by CoreBoost so named non-busy threads and
// persistently unnamed OS/driver threads are not reopened and queried every second, while exited
// thread IDs are pruned so OS-reused TIDs are always inspected fresh.
class CoreBoostTracker {
public:
    static constexpr std::uint8_t kMaxUnnamedProbes = 3;
    static constexpr std::uint8_t kSettled = 0xFF;

    bool ShouldProbe(std::uint32_t tid) const {
        const auto it = m_state.find(tid);
        return it == m_state.end() || it->second < kMaxUnnamedProbes;
    }

    // Returns true if this TID had never been seen in a previous snapshot.
    bool NoteSeen(std::uint32_t tid) {
        return m_state.find(tid) == m_state.end();
    }

    void MarkSettled(std::uint32_t tid) {
        m_state[tid] = kSettled;
    }

    void MarkUnnamed(std::uint32_t tid) {
        auto& count = m_state[tid];
        if (count != kSettled && count < kMaxUnnamedProbes) {
            ++count;
        }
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
    std::unordered_map<std::uint32_t, std::uint8_t> m_state;
};

#endif
