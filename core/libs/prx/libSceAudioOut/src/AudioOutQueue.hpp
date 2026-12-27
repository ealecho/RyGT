#ifndef CORE_LIBS_PRX_LIBSCEAUDIOOUT_SRC_AUDIOOUTQUEUE_HPP
#define CORE_LIBS_PRX_LIBSCEAUDIOOUT_SRC_AUDIOOUTQUEUE_HPP

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

// FIX-RT-176: pure queue sizing, stall detection and lock-ordering helpers for libSceAudioOut.
static constexpr std::size_t AUDIO_OUT_PORTS_MAX = 32;

inline std::uint32_t AudioOutMinQueuedBytes(
    std::uint32_t samplesNum,
    std::uint32_t freq,
    std::uint32_t queueSize,
    std::uint64_t targetLatencyUs) {
    const std::uint64_t bufferUs = freq != 0 ? (1000000ULL * samplesNum) / freq : 0;
    const std::uint32_t buffers = bufferUs != 0
        ? static_cast<std::uint32_t>((targetLatencyUs + bufferUs - 1) / bufferUs)
        : 2u;
    return queueSize * std::clamp(buffers, 2u, 16u);
}

// Silence primed ahead of the first block and after an isolated underrun (when the SDL queue ran
// dry) so scheduling jitter on the game's mixer thread does not immediately starve the device again.
// Capped at 25% of minQueuedBytes (~20 ms at 80 ms target) and rounded down to whole output frames.
inline std::uint32_t AudioOutUnderrunCushionBytes(
    std::uint32_t minQueuedBytes,
    std::uint32_t outputFrameBytes) {
    if (outputFrameBytes == 0) {
        return 0;
    }
    const std::uint32_t quarter = minQueuedBytes / 4u;
    return (quarter / outputFrameBytes) * outputFrameBytes;
}

// Rate-limits underrun silence priming: if the producer is briefly running slower than real time,
// priming silence on every empty check injects repeated choppy gaps. Prime at start (lastPrimeUs == 0)
// or at most once per cooldown interval.
inline bool AudioOutShouldPrimeCushion(
    std::uint64_t nowUs,
    std::uint64_t lastPrimeUs,
    std::uint64_t cooldownUs) {
    return lastPrimeUs == 0 || (nowUs > lastPrimeUs && (nowUs - lastPrimeUs) >= cooldownUs);
}

// A drain wait that timed out without consuming a single byte indicates a wedged or disconnected
// audio backend rather than transient backpressure.
inline bool AudioOutDrainStalled(std::uint32_t initialQueued, std::uint32_t finalQueued) {
    return initialQueued > 0 && finalQueued >= initialQueued;
}

// Validates 1-based port handles and produces unique 0-based port indices in strictly ascending
// order so sceAudioOutOutputs can acquire per-port locks without deadlocking or relocking a port.
inline bool AudioOutCollectLockOrder(
    const int* handles,
    std::size_t count,
    std::array<std::size_t, AUDIO_OUT_PORTS_MAX>& sortedIndices,
    std::size_t& outCount) {
    outCount = 0;
    if (handles == nullptr || count == 0) {
        return false;
    }
    for (std::size_t i = 0; i < count; i++) {
        const int handle = handles[i];
        if (handle < 1 || static_cast<std::size_t>(handle) > AUDIO_OUT_PORTS_MAX) {
            return false;
        }
        const std::size_t idx = static_cast<std::size_t>(handle - 1);
        bool seen = false;
        for (std::size_t j = 0; j < outCount; j++) {
            if (sortedIndices[j] == idx) {
                seen = true;
                break;
            }
        }
        if (!seen) {
            sortedIndices[outCount++] = idx;
        }
    }
    std::sort(sortedIndices.begin(), sortedIndices.begin() + static_cast<std::ptrdiff_t>(outCount));
    return true;
}

#endif
