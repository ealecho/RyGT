// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once
#include <bit>
#include <cstdint>
#include <memory>
#include <vector>

namespace Native {

// Rounds `bytes` up to a power-of-two size class >= `min_bytes` when the rounded size fits within
// `max_pooled`; returns 0 when the request should bypass the pool and allocate exact `bytes`.
inline std::uint64_t PoolSizeClass(std::uint64_t bytes, std::uint64_t min_bytes, std::uint64_t max_pooled) noexcept {
    if (bytes == 0 || bytes > max_pooled || max_pooled == 0) return 0;
    if (bytes <= min_bytes) return min_bytes <= max_pooled ? min_bytes : 0;
    if (bytes > (std::uint64_t{1} << 63)) return 0;
    const std::uint64_t rounded = std::bit_ceil(bytes);
    return rounded <= max_pooled ? rounded : 0;
}
// Buffers may be reused only after the submission that read them has completed.
template <class Buffer, std::uint64_t LimitBytes = 256ull * 1024 * 1024>
class RetiredSnapshotPool {
public:
    static constexpr std::uint64_t Limit = LimitBytes;
    bool Empty() const { return buffers.empty(); }
    std::uint64_t RetainedBytes() const { return retained_bytes; }
    std::unique_ptr<Buffer> Take(std::uint64_t bytes, std::uint64_t completed_tick) {
        for (auto it = buffers.begin(); it != buffers.end(); ++it) {
            if (it->tick <= completed_tick && it->buffer->Size() == bytes) {
                auto result = std::move(it->buffer);
                retained_bytes -= result->Size();
                buffers.erase(it);
                return result;
            }
        }
        return {};
    }
    // A rejected buffer remains owned by the caller for normal deferred destruction.
    bool Retire(std::unique_ptr<Buffer>& buffer, std::uint64_t tick) {
        if (!buffer || !tick || buffer->Size() > Limit - retained_bytes) return false;
        try {
            if (buffers.size() == buffers.capacity())
                buffers.reserve(buffers.empty() ? 8 : buffers.size() * 2);
        } catch (...) {
            return false;
        }
        const auto bytes = buffer->Size();
        buffers.push_back({std::move(buffer), tick});
        retained_bytes += bytes;
        return true;
    }
private:
    struct Retired { std::unique_ptr<Buffer> buffer; std::uint64_t tick; };
    std::vector<Retired> buffers;
    std::uint64_t retained_bytes{};
};
} // namespace Native
