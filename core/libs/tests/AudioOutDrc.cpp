// FIX-RT-184: unit tests for AudioOutDrc (zero-copy passthrough at 60 fps, underrun prevention
// during 58 fps and 47 fps dips, phase continuity across block boundaries, and S16/F32 bounds).
#include "prx/libSceAudioOut/src/AudioOutDrc.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace {

int failures = 0;

void Expect(bool cond, const char* expr, int line) {
    if (cond) return;
    std::printf("FAIL line %d: %s\n", line, expr);
    ++failures;
}

#define CHECK(cond) Expect((cond), #cond, __LINE__)

constexpr std::uint32_t kRate = 48000;
constexpr std::uint32_t kBlockFrames = 256;
constexpr std::uint32_t kChannels = 2;
constexpr std::uint32_t kFrameBytesF32 = kChannels * sizeof(float);
constexpr std::uint32_t kBlockBytesF32 = kBlockFrames * kFrameBytesF32;
constexpr std::uint32_t kTargetQueuedBytes = 15 * kBlockBytesF32; // ~80 ms

void FillSineF32(std::vector<float>& buf, std::uint64_t& sampleIdx, double freqHz) {
    buf.resize(kBlockFrames * kChannels);
    constexpr double kTwoPi = 6.28318530717958647692;
    for (std::uint32_t i = 0; i < kBlockFrames; ++i) {
        const float s = static_cast<float>(std::sin(kTwoPi * freqHz * static_cast<double>(sampleIdx) / kRate));
        buf[i * kChannels + 0] = s;
        buf[i * kChannels + 1] = -s;
        ++sampleIdx;
    }
}

void TestPassthroughAt60Fps() {
    AudioOutDrc drc;
    std::vector<float> in;
    std::uint64_t idx = 0;
    // Steady queue near target (76 ms out of 80 ms): must stay exact zero-copy passthrough.
    const std::uint32_t steadyQueued = static_cast<std::uint32_t>(kTargetQueuedBytes * 0.95);
    for (int b = 0; b < 40; ++b) {
        FillSineF32(in, idx, 440.0);
        const AudioOutDrcOutput out = drc.Process(
            in.data(), kBlockBytesF32, AudioOutDrcFormat::F32, kChannels, steadyQueued, kTargetQueuedBytes);
        CHECK(out.data == in.data());
        CHECK(out.bytes == kBlockBytesF32);
        CHECK(!out.stretched);
        CHECK(drc.CurrentStretch() == 0.0);
        CHECK(!drc.IsResampling());
    }
}

void TestSustainedSlowDipAndRecovery(double fps, double maxAllowedStepDelta, std::uint32_t targetBlocks = 15, double minExpectedMs = 10.0) {
    AudioOutDrc drc;
    std::vector<float> in;
    std::uint64_t idx = 0;

    const std::uint32_t targetQueuedBytes = targetBlocks * kBlockBytesF32;
    // Simulate SDL audio queue draining at real time (48 kHz) while producer feeds at `fps / 60`.
    double queuedFrames = static_cast<double>(targetQueuedBytes / kFrameBytesF32);
    const double blockRealTimeFrames = static_cast<double>(kBlockFrames);
    const double drainedPerBlockAt60 = blockRealTimeFrames;
    const double drainedPerBlockSlow = blockRealTimeFrames * (60.0 / fps);

    std::uint32_t underruns = 0;
    double minQueuedMs = 1e9;
    float prevOutSample = 0.0f;
    bool havePrevOut = false;
    double maxDelta = 0.0;

    // Phase 1: 30 blocks at 60 fps (primed & locked).
    // Phase 2: 300 blocks (~1.6 s) at `fps` (e.g. 58 fps or 47 fps).
    // Phase 3: 250 blocks (~1.3 s) back at 60 fps (must smoothly return to 1.0x passthrough).
    for (int b = 0; b < 580; ++b) {
        const bool slow = (b >= 30 && b < 330);
        const double drain = slow ? drainedPerBlockSlow : drainedPerBlockAt60;
        queuedFrames -= drain;
        if (queuedFrames <= 0.0) {
            ++underruns;
            queuedFrames = 0.0;
        }
        const double qMs = queuedFrames * 1000.0 / kRate;
        if (qMs < minQueuedMs) minQueuedMs = qMs;

        // Device pacing caps queue at target when running at 60 fps.
        const double maxFrames = static_cast<double>(targetQueuedBytes / kFrameBytesF32);
        if (!slow && queuedFrames > maxFrames) {
            queuedFrames = maxFrames;
        }

        FillSineF32(in, idx, 220.0);
        const std::uint32_t qBytes = static_cast<std::uint32_t>(queuedFrames) * kFrameBytesF32;
        const AudioOutDrcOutput out = drc.Process(
            in.data(), kBlockBytesF32, AudioOutDrcFormat::F32, kChannels, qBytes, targetQueuedBytes);

        CHECK(out.data != nullptr);
        CHECK((out.bytes % kFrameBytesF32) == 0);
        const std::uint32_t outFrames = out.bytes / kFrameBytesF32;
        CHECK(outFrames >= kBlockFrames);

        // Verify waveform continuity across every single sample and every block boundary (zero clicks!).
        const auto* samples = static_cast<const float*>(out.data);
        for (std::uint32_t i = 0; i < outFrames; ++i) {
            const float s = samples[i * kChannels];
            if (havePrevOut) {
                const double d = std::fabs(static_cast<double>(s) - static_cast<double>(prevOutSample));
                if (d > maxDelta) maxDelta = d;
            }
            prevOutSample = s;
            havePrevOut = true;
        }

        queuedFrames += static_cast<double>(outFrames);
        if (!slow && queuedFrames > maxFrames) {
            queuedFrames = maxFrames;
        }
    }

    CHECK(underruns == 0);
    CHECK(minQueuedMs > minExpectedMs);
    CHECK(maxDelta < maxAllowedStepDelta);
    // By the end of Phase 3, controller must have cleanly returned to exact passthrough.
    CHECK(drc.CurrentStretch() == 0.0);
    CHECK(!drc.IsResampling());
}

void TestEightChannelStretch() {
    AudioOutDrc drc;
    constexpr std::uint32_t ch = 8;
    constexpr std::uint32_t frameBytes = ch * sizeof(float);
    constexpr std::uint32_t blockBytes = kBlockFrames * frameBytes;
    constexpr std::uint32_t targetBytes = 15 * blockBytes;
    std::vector<float> buf(kBlockFrames * ch, 0.0f);
    for (int b = 0; b < 20; ++b) {
        for (std::uint32_t f = 0; f < kBlockFrames; ++f) {
            for (std::uint32_t c = 0; c < ch; ++c) {
                buf[f * ch + c] = static_cast<float>(c + 1) * 0.1f;
            }
        }
        const std::uint32_t qBytes = b < 8 ? targetBytes : targetBytes / 4;
        const AudioOutDrcOutput out = drc.Process(
            buf.data(), blockBytes, AudioOutDrcFormat::F32, ch, qBytes, targetBytes);
        CHECK(out.data != nullptr);
        CHECK((out.bytes % frameBytes) == 0);
        if (b >= 12) {
            CHECK(out.stretched);
            const auto* s = static_cast<const float*>(out.data);
            const std::uint32_t outFrames = out.bytes / frameBytes;
            for (std::uint32_t c = 0; c < ch; ++c) {
                const float expected = static_cast<float>(c + 1) * 0.1f;
                CHECK(std::fabs(s[(outFrames - 1) * ch + c] - expected) < 1e-4f);
            }
        }
    }
}

void TestS16AndInvalidInputs() {
    AudioOutDrc drc;
    std::vector<std::int16_t> s16(kBlockFrames * kChannels, 0);
    const std::uint32_t blockBytesS16 = kBlockFrames * kChannels * sizeof(std::int16_t);
    const std::uint32_t targetS16 = 15 * blockBytesS16;

    // Prime on 10 blocks, then feed low queue to exercise S16 interpolation & clamping.
    for (int b = 0; b < 25; ++b) {
        for (std::uint32_t i = 0; i < kBlockFrames; ++i) {
            const std::int16_t v = (i % 2 == 0) ? 32767 : -32768;
            s16[i * 2 + 0] = v;
            s16[i * 2 + 1] = static_cast<std::int16_t>(v / 2);
        }
        const std::uint32_t qBytes = b < 10 ? targetS16 : targetS16 / 4;
        const AudioOutDrcOutput out = drc.Process(
            s16.data(), blockBytesS16, AudioOutDrcFormat::S16, kChannels, qBytes, targetS16);
        CHECK(out.data != nullptr);
        CHECK((out.bytes % (kChannels * sizeof(std::int16_t))) == 0);
        if (b >= 15) {
            CHECK(out.stretched);
            CHECK(out.bytes > blockBytesS16);
        }
    }

    // Unsupported format / bad channel count / zero bytes must safely passthrough.
    const AudioOutDrcOutput unsup = drc.Process(
        s16.data(), blockBytesS16, AudioOutDrcFormat::Unsupported, kChannels, 0, targetS16);
    CHECK(unsup.data == s16.data() && unsup.bytes == blockBytesS16 && !unsup.stretched);

    const AudioOutDrcOutput badCh = drc.Process(
        s16.data(), blockBytesS16, AudioOutDrcFormat::S16, 12, 0, targetS16);
    CHECK(badCh.data == s16.data() && badCh.bytes == blockBytesS16 && !badCh.stretched);

    // Oversized block exceeding kMaxOutputBytes must bypass DRC and reset state cleanly.
    std::vector<float> huge(80000, 0.25f);
    const std::uint32_t hugeBytes = static_cast<std::uint32_t>(huge.size() * sizeof(float));
    const AudioOutDrcOutput hugeOut = drc.Process(
        huge.data(), hugeBytes, AudioOutDrcFormat::F32, kChannels, 0, hugeBytes);
    CHECK(hugeOut.data == huge.data() && hugeOut.bytes == hugeBytes && !hugeOut.stretched);
    CHECK(drc.CurrentStretch() == 0.0 && !drc.IsResampling());
}

}  // namespace

int main() {
    TestPassthroughAt60Fps();
    // 220 Hz sine at 48 kHz has max per-sample delta 2*pi*220/48000 = 0.0288; allow < 0.05 to catch any click.
    TestSustainedSlowDipAndRecovery(58.0, 0.05);
    TestSustainedSlowDipAndRecovery(47.0, 0.05);
    TestSustainedSlowDipAndRecovery(47.0, 0.05, 8, 4.0);
    TestEightChannelStretch();
    TestS16AndInvalidInputs();
    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    return 0;
}
