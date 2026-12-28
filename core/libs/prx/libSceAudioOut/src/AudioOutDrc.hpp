#ifndef CORE_LIBS_PRX_LIBSCEAUDIOOUT_SRC_AUDIOOUTDRC_HPP
#define CORE_LIBS_PRX_LIBSCEAUDIOOUT_SRC_AUDIOOUTDRC_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

// FIX-RT-184: Dynamic Rate Control (adaptive audio time-stretch) for libSceAudioOut.
//
// Games whose audio submission is paced by video frames (e.g. GT7) feed audio slightly slower
// than 48 kHz whenever frame time dips above 16.67 ms (e.g. 47-59 fps). Without rate control,
// the SDL playback queue drains to 0 ms and every 5.33 ms audio block hits a hard zero-filled
// underrun gap (audible crackling).
//
// When queue fill stays at or above the low-water mark (normal 60 fps operation), this
// controller performs zero-copy, bit-identical passthrough. When fill drops below the
// low-water mark, it smoothly stretches output frames using phase-continuous linear
// interpolation so the playback buffer stays above zero with zero clicks on entry or exit.
enum class AudioOutDrcFormat {
    Unsupported,
    F32,
    S16,
};

struct AudioOutDrcOutput {
    const void* data = nullptr;
    std::uint32_t bytes = 0;
    bool stretched = false;
};

class AudioOutDrc {
public:
    static constexpr std::uint32_t kMaxChannels = 8;
    // Cap per-port resampler scratch memory (256 KB covers up to 8ch F32 @ 2048 frames * 1.22x).
    static constexpr std::size_t kMaxOutputBytes = 256u * 1024u;
    // Maximum output length multiplier is 1.0 + kMaxStretch = 1.22x (absorbs dips down to ~49.2 fps
    // without noticeable harmonic engine-note pitch warble).
    static constexpr double kMaxStretch = 0.22;
    static constexpr double kLowWaterFill = 0.65;
    static constexpr double kRecoverFill = 0.78;
    static constexpr double kKp = 0.45;
    static constexpr double kKi = 0.05;
    static constexpr double kEmergencyFill = 0.20;
    static constexpr double kEmergencyKp = 0.65;
    static constexpr double kAttackSlew = 0.015;
    static constexpr double kReleaseSlew = 0.004;
    static constexpr double kPassthroughEps = 1e-4;
    static constexpr std::uint32_t kPrimeBlocks = 8;

    void Reset() {
        m_primed = false;
        m_blocksSeen = 0;
        m_hasPrevFrame = false;
        m_resampling = false;
        m_integral = 0.0;
        m_stretch = 0.0;
        m_pos = 0.0;
        m_prevFrame.fill(0.0f);
    }

    double CurrentStretch() const { return m_stretch; }
    bool IsResampling() const { return m_resampling; }

    AudioOutDrcOutput Process(
        const void* inData,
        std::uint32_t inBytes,
        AudioOutDrcFormat format,
        std::uint32_t channels,
        std::uint32_t queuedBytes,
        std::uint32_t targetQueuedBytes) {
        if (inData == nullptr || inBytes == 0 || format == AudioOutDrcFormat::Unsupported ||
            channels == 0 || channels > kMaxChannels || targetQueuedBytes == 0) {
            return {inData, inBytes, false};
        }

        const std::uint32_t sampleBytes =
            format == AudioOutDrcFormat::F32 ? static_cast<std::uint32_t>(sizeof(float))
                                             : static_cast<std::uint32_t>(sizeof(std::int16_t));
        const std::uint32_t frameBytes = channels * sampleBytes;
        if (frameBytes == 0 || (inBytes % frameBytes) != 0) {
            return {inData, inBytes, false};
        }
        const std::uint32_t inFrames = inBytes / frameBytes;
        if (inFrames < 2) {
            return {inData, inBytes, false};
        }
        const std::uint64_t maxOutFrames64 =
            static_cast<std::uint64_t>(std::ceil(static_cast<double>(inFrames) * (1.0 + kMaxStretch))) + 4ULL;
        if (maxOutFrames64 > kMaxOutputBytes / frameBytes) {
            Reset();
            return {inData, inBytes, false};
        }
        const std::uint32_t maxOutFrames = static_cast<std::uint32_t>(maxOutFrames64);

        const double fill = std::clamp(
            static_cast<double>(queuedBytes) / static_cast<double>(targetQueuedBytes),
            0.0, 2.0);

        ++m_blocksSeen;
        if (!m_primed) {
            if (fill >= 0.50 || m_blocksSeen >= kPrimeBlocks) {
                m_primed = true;
            } else {
                SaveLastFrame(inData, format, channels, inFrames);
                return {inData, inBytes, false};
            }
        }

        // Update PI controller target stretch.
        double desiredStretch = 0.0;
        if (fill < kLowWaterFill) {
            const double err = kLowWaterFill - fill;
            m_integral = std::clamp(m_integral + kKi * err, 0.0, kMaxStretch);
            double emergency = 0.0;
            if (fill < kEmergencyFill) {
                emergency = kEmergencyKp * (kEmergencyFill - fill);
            }
            desiredStretch = std::clamp(kKp * err + emergency + m_integral, 0.0, kMaxStretch);
        } else if (fill >= kRecoverFill) {
            const double excess = std::min(fill - kRecoverFill, 0.5);
            m_integral = std::max(0.0, m_integral - kKi * (0.25 + excess));
            desiredStretch = m_integral;
        } else {
            // Neutral hysteresis band [0.65, 0.78): hold steady integral to avoid hunting.
            desiredStretch = m_integral;
        }

        // Asymmetric slew rate: react quickly when draining, glide smoothly back when 60 fps returns.
        if (desiredStretch > m_stretch) {
            m_stretch = std::min(desiredStretch, m_stretch + kAttackSlew);
        } else {
            m_stretch = std::max(desiredStretch, m_stretch - kReleaseSlew);
        }
        if (m_stretch < kPassthroughEps && desiredStretch < kPassthroughEps) {
            m_stretch = 0.0;
        }

        // Fast zero-copy passthrough when no stretch is active and phase is already aligned.
        if (m_stretch == 0.0 && !m_resampling) {
            SaveLastFrame(inData, format, channels, inFrames);
            return {inData, inBytes, false};
        }

        // Need at least one previous boundary frame to interpolate cleanly across the block edge.
        if (!m_hasPrevFrame) {
            SaveLastFrame(inData, format, channels, inFrames);
            return {inData, inBytes, false};
        }

        // Smooth exit block: walk residual fractional phase m_pos in [-1, 0) back to exact 0.0
        // over inFrames samples with constant step = 1 + (-m_pos)/inFrames (<= 1.004x at 256f).
        if (m_stretch == 0.0 && m_resampling) {
            const double missing = -m_pos;
            const double step = 1.0 + missing / static_cast<double>(inFrames);
            EnsureBuffer(static_cast<std::size_t>(inFrames) * frameBytes);
            double p = m_pos;
            for (std::uint32_t out = 0; out < inFrames; ++out) {
                WriteInterpolatedFrame(inData, format, channels, inFrames, p, out);
                p += step;
            }
            SaveLastFrame(inData, format, channels, inFrames);
            m_pos = 0.0;
            m_resampling = false;
            return {m_outBuf.data(), inFrames * frameBytes, true};
        }

        // Active stretch: step < 1.0 consumes input slower than output, lengthening the block.
        const double step = 1.0 / (1.0 + m_stretch);
        if (!m_resampling) {
            // Last emitted passthrough frame was x_prev[N-1] (index -1.0 in current block).
            m_pos = -1.0 + step;
            m_resampling = true;
        }

        EnsureBuffer(static_cast<std::size_t>(maxOutFrames) * frameBytes);

        std::uint32_t outFrames = 0;
        const double limit = static_cast<double>(inFrames - 1);
        double p = m_pos;
        while (p < limit && outFrames < maxOutFrames) {
            WriteInterpolatedFrame(inData, format, channels, inFrames, p, outFrames);
            p += step;
            ++outFrames;
        }

        SaveLastFrame(inData, format, channels, inFrames);
        m_pos = std::clamp(p - static_cast<double>(inFrames), -1.0, 0.0);
        if (m_pos == 0.0) {
            // Exact alignment reached; keep resampling flag coherent.
            m_pos = -1e-12;
        }
        return {m_outBuf.data(), outFrames * frameBytes, true};
    }

private:
    void EnsureBuffer(std::size_t bytes) {
        if (m_outBuf.size() < bytes) {
            m_outBuf.resize(bytes);
        }
    }

    void SaveLastFrame(const void* inData, AudioOutDrcFormat format, std::uint32_t channels, std::uint32_t inFrames) {
        const std::size_t base = static_cast<std::size_t>(inFrames - 1) * channels;
        if (format == AudioOutDrcFormat::F32) {
            const auto* src = static_cast<const float*>(inData);
            for (std::uint32_t c = 0; c < channels; ++c) {
                m_prevFrame[c] = src[base + c];
            }
        } else {
            const auto* src = static_cast<const std::int16_t*>(inData);
            for (std::uint32_t c = 0; c < channels; ++c) {
                m_prevFrame[c] = static_cast<float>(src[base + c]);
            }
        }
        m_hasPrevFrame = true;
    }

    void WriteInterpolatedFrame(
        const void* inData,
        AudioOutDrcFormat format,
        std::uint32_t channels,
        std::uint32_t inFrames,
        double pos,
        std::uint32_t outFrame) {
        const int idx = static_cast<int>(std::floor(pos));
        const float frac = static_cast<float>(pos - static_cast<double>(idx));
        const std::size_t outBase = static_cast<std::size_t>(outFrame) * channels;

        if (format == AudioOutDrcFormat::F32) {
            const auto* src = static_cast<const float*>(inData);
            auto* dst = reinterpret_cast<float*>(m_outBuf.data());
            if (idx < 0) {
                for (std::uint32_t c = 0; c < channels; ++c) {
                    const float s0 = m_prevFrame[c];
                    const float s1 = src[c];
                    dst[outBase + c] = s0 + (s1 - s0) * frac;
                }
            } else {
                const std::uint32_t i0 = std::min(static_cast<std::uint32_t>(idx), inFrames - 1u);
                const std::uint32_t i1 = std::min(i0 + 1u, inFrames - 1u);
                const std::size_t b0 = static_cast<std::size_t>(i0) * channels;
                const std::size_t b1 = static_cast<std::size_t>(i1) * channels;
                for (std::uint32_t c = 0; c < channels; ++c) {
                    const float s0 = src[b0 + c];
                    const float s1 = src[b1 + c];
                    dst[outBase + c] = s0 + (s1 - s0) * frac;
                }
            }
        } else {
            const auto* src = static_cast<const std::int16_t*>(inData);
            auto* dst = reinterpret_cast<std::int16_t*>(m_outBuf.data());
            if (idx < 0) {
                for (std::uint32_t c = 0; c < channels; ++c) {
                    const float s0 = m_prevFrame[c];
                    const float s1 = static_cast<float>(src[c]);
                    const long rounded = std::lround(s0 + (s1 - s0) * frac);
                    dst[outBase + c] = static_cast<std::int16_t>(std::clamp(rounded, -32768L, 32767L));
                }
            } else {
                const std::uint32_t i0 = std::min(static_cast<std::uint32_t>(idx), inFrames - 1u);
                const std::uint32_t i1 = std::min(i0 + 1u, inFrames - 1u);
                const std::size_t b0 = static_cast<std::size_t>(i0) * channels;
                const std::size_t b1 = static_cast<std::size_t>(i1) * channels;
                for (std::uint32_t c = 0; c < channels; ++c) {
                    const float s0 = static_cast<float>(src[b0 + c]);
                    const float s1 = static_cast<float>(src[b1 + c]);
                    const long rounded = std::lround(s0 + (s1 - s0) * frac);
                    dst[outBase + c] = static_cast<std::int16_t>(std::clamp(rounded, -32768L, 32767L));
                }
            }
        }
    }

    bool m_primed = false;
    std::uint32_t m_blocksSeen = 0;
    bool m_hasPrevFrame = false;
    bool m_resampling = false;
    double m_integral = 0.0;
    double m_stretch = 0.0;
    double m_pos = 0.0;
    std::array<float, kMaxChannels> m_prevFrame{};
    std::vector<std::uint8_t> m_outBuf;
};

#endif
