#include <cstdlib>
#include <cstdio>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <vector>
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif
#include <prx/libc/include/General.hpp>

#include "SDL.h"
#include "SceTypes.hpp"
#include "prx/libkernel/Time/include/Time.hpp"
#include "AudioOutDrc.hpp"
#include "AudioOutQueue.hpp"
#include "PadSoundCard.hpp"

static constexpr int PORT_TYPE_MAIN = 0;
static constexpr int PORT_TYPE_BGM = 1;
static constexpr int PORT_TYPE_VOICE = 2;
static constexpr int PORT_TYPE_PERSONAL = 3;
static constexpr int PORT_TYPE_PADSPK = 4;
static constexpr int PORT_TYPE_VIBRATION = 10;
static constexpr int PORT_TYPE_AUDIO3D = 126;
static constexpr int PORT_TYPE_AUX = 127;

static constexpr int PORTS_MAX = static_cast<int>(AUDIO_OUT_PORTS_MAX);
static constexpr int DEFAULT_VOLUME = 32768;
static constexpr std::uint32_t FORMAT_MASK = 0xFFu;
// FIX-RT-176: 80 ms target buffer absorbs 20-25 ms Bluetooth A2DP bursts and heavy scene spikes
// while keeping imperceptible latency.
static constexpr std::uint64_t TARGET_LATENCY_US = 80000;
static constexpr std::uint64_t DRAIN_TIMEOUT_US = 200000;
static constexpr std::uint64_t DRAIN_SLEEP_US = 1000;
// FIX-RT-176: retry interval when reopening a stopped or unavailable main audio device.
static constexpr std::uint64_t DEVICE_PROBE_INTERVAL_US = 2000000;
// FIX-RT-176: minimum interval between underrun silence primes so sustained slow periods never
// inject repeated choppy silence gaps.
static constexpr std::uint64_t CUSHION_COOLDOWN_US = 2000000;

// FEAT-RT-174: the controller speaker port.
static constexpr std::uint64_t PAD_PROBE_INTERVAL_US = 2000000;
static constexpr std::uint32_t PAD_CUSHION_MS = 40;
static constexpr std::uint32_t PAD_MAX_QUEUED_MS = 80;
static constexpr std::uint32_t PAD_SAMPLE_RATE = 48000;   // what OpenPadSoundCard opens
static constexpr Uint16 PAD_DEVICE_SAMPLES = 512;
static constexpr int PAD_VOLUME_MAX = 400;

enum class Format {
    Unknown,
    S16Mono,
    S16Stereo,
    S16_8Ch,
    F32Mono,
    F32Stereo,
    F32_8Ch,
    S16_8ChStd,
    F32_8ChStd,
};

static bool formatIsFloat(Format f) {
    return f == Format::F32Mono || f == Format::F32Stereo ||
           f == Format::F32_8Ch || f == Format::F32_8ChStd;
}

static bool formatIsStd(Format f) {
    return f == Format::S16_8ChStd || f == Format::F32_8ChStd;
}

static int channelsForFormat(Format f) {
    switch (f) {
        case Format::S16Mono:
        case Format::F32Mono:
            return 1;
        case Format::S16Stereo:
        case Format::F32Stereo:
            return 2;
        case Format::S16_8Ch:
        case Format::F32_8Ch:
        case Format::S16_8ChStd:
        case Format::F32_8ChStd:
            return 8;
        default:
            throw std::runtime_error("channelsForFormat: unknown format");
    }
}

static SDL_AudioFormat sdlFormat(Format f) {
    return formatIsFloat(f) ? AUDIO_F32SYS : AUDIO_S16SYS;
}

static std::uint32_t bytesPerSample(Format f) {
    return formatIsFloat(f) ? sizeof(float) : sizeof(std::int16_t);
}

struct Port {
    std::mutex mutex;
    std::atomic<bool> used{false};
    int type = 0;
    std::uint32_t samplesNum = 0;
    std::uint32_t freq = 0;
    Format format = Format::Unknown;
    int channels = 0;
    int volume[8] = {};
    std::uint64_t lastOutputTime = 0;
    SDL_AudioDeviceID device = 0;
    SDL_AudioSpec spec = {};
    SDL_AudioCVT baseCvt = {};
    bool cvtNeeded = false;
    std::uint64_t nextDeviceProbe = 0;
    std::vector<std::uint8_t> prepareBuf;
    std::vector<std::uint8_t> convertBuf;
    std::vector<std::uint8_t> silenceBuf;
    std::uint64_t lastCushionUs = 0;
    std::uint64_t secondaryStallStartUs = 0;
    std::uint32_t secondaryStallQueued = 0;
    float tracePeak = 0.0f;   // APS5_TRACE_AUDIOOUT: loudest sample since the last report
    std::uint32_t traceBlocks = 0;
    std::uint32_t traceUnderruns = 0;
    std::uint32_t traceMinQueuedBytes = std::numeric_limits<std::uint32_t>::max();
    std::uint64_t traceLastCallUs = 0;
    std::uint64_t traceMaxGapUs = 0;
    bool traceHasQueued = false;
    PadSoundCard pad;                       // PORT_TYPE_PADSPK: the controller's sound card, when there is one
    std::uint64_t nextPadProbe = 0;
    std::uint64_t nextPadRoute = 0;
    std::vector<float> padMix;
    std::vector<float> padFrames;
    std::vector<float> padSilence;
    AudioOutDrc drc;
};

// FIX-RT-176: strict lock order g_openMutex -> g_ports[0..31].mutex (ascending) -> (g_sdlMutex | g_padRouteMutex)
// so draining/sleeping on one port never stalls other audio ports.
static std::mutex g_openMutex;
static std::mutex g_sdlMutex;
static std::mutex g_padRouteMutex;
static Port g_ports[PORTS_MAX];
static bool g_sdlInitialized = false;
static PadSpeakerRoute g_padRoute;

static int portIndex(const Port& port) {
    return static_cast<int>(&port - g_ports);
}

static void resetPortState(Port& port) {
    port.used.store(false, std::memory_order_release);
    port.type = 0;
    port.samplesNum = 0;
    port.freq = 0;
    port.format = Format::Unknown;
    port.channels = 0;
    std::memset(port.volume, 0, sizeof(port.volume));
    port.lastOutputTime = 0;
    port.device = 0;
    port.spec = {};
    port.baseCvt = {};
    port.cvtNeeded = false;
    port.nextDeviceProbe = 0;
    std::vector<std::uint8_t>{}.swap(port.prepareBuf);
    std::vector<std::uint8_t>{}.swap(port.convertBuf);
    std::vector<std::uint8_t>{}.swap(port.silenceBuf);
    port.lastCushionUs = 0;
    port.secondaryStallStartUs = 0;
    port.secondaryStallQueued = 0;
    port.tracePeak = 0.0f;
    port.traceBlocks = 0;
    port.traceUnderruns = 0;
    port.traceMinQueuedBytes = std::numeric_limits<std::uint32_t>::max();
    port.traceLastCallUs = 0;
    port.traceMaxGapUs = 0;
    port.traceHasQueued = false;
    port.pad = {};
    port.nextPadProbe = 0;
    port.nextPadRoute = 0;
    std::vector<float>{}.swap(port.padMix);
    std::vector<float>{}.swap(port.padFrames);
    std::vector<float>{}.swap(port.padSilence);
    port.drc.Reset();
}

static bool ensureSdlAudio() {
    std::lock_guard<std::mutex> lock(g_sdlMutex);
    if (g_sdlInitialized) {
        return true;
    }
    if (SDL_InitSubSystem(SDL_INIT_AUDIO) < 0) {
        return false;
    }
    g_sdlInitialized = true;
    return true;
}

static bool sdlAudioReady() {
    std::lock_guard<std::mutex> lock(g_sdlMutex);
    return SDL_WasInit(SDL_INIT_AUDIO) != 0;
}

static bool openDevice(Port& port) {
    if (!ensureSdlAudio()) {
        return false;
    }
    SDL_AudioSpec desired{};
    desired.freq = static_cast<int>(port.freq);
    desired.format = sdlFormat(port.format);
    desired.channels = static_cast<Uint8>(port.channels);
    desired.samples = static_cast<Uint16>(port.samplesNum);
    desired.callback = nullptr;
    SDL_AudioSpec obtained{};
    port.device = SDL_OpenAudioDevice(nullptr, 0, &desired, &obtained, SDL_AUDIO_ALLOW_ANY_CHANGE);
    if (port.device == 0) {
        return false;
    }
    // FIX-RT-176: build the format converter once on device open and pre-size port buffers instead
    // of rebuilding SDL_AudioCVT and allocating vectors on every audio block.
    SDL_AudioCVT cvt{};
    const int cvtResult = SDL_BuildAudioCVT(
        &cvt,
        sdlFormat(port.format), static_cast<Uint8>(port.channels), static_cast<int>(port.freq),
        obtained.format, obtained.channels, obtained.freq);
    if (cvtResult < 0) {
        std::fprintf(stderr, "[audioout] FIX-RT-176 port %d: SDL_BuildAudioCVT failed: %s\n",
                     portIndex(port) + 1, SDL_GetError());
        SDL_CloseAudioDevice(port.device);
        port.device = 0;
        port.spec = {};
        port.baseCvt = {};
        port.cvtNeeded = false;
        port.silenceBuf.clear();
        return false;
    }
    port.spec = obtained;
    port.baseCvt = cvt;
    port.cvtNeeded = cvtResult > 0;
    port.silenceBuf.clear();
    port.drc.Reset();
    const std::size_t preparedSize = static_cast<std::size_t>(port.samplesNum) *
        static_cast<std::size_t>(port.channels) * bytesPerSample(port.format);
    port.prepareBuf.reserve(preparedSize);
    if (port.cvtNeeded && cvt.len_mult > 0) {
        port.convertBuf.reserve(preparedSize * static_cast<std::size_t>(cvt.len_mult));
    }
    SDL_PauseAudioDevice(port.device, 0);
    return true;
}

static void closeDevice(Port& port) {
    if (port.device != 0 && sdlAudioReady()) {
        SDL_ClearQueuedAudio(port.device);
        SDL_CloseAudioDevice(port.device);
    }
    port.device = 0;
    port.spec = {};
    port.baseCvt = {};
    port.cvtNeeded = false;
    port.silenceBuf.clear();
    port.drc.Reset();
}

// FIX-RT-184: Dynamic Rate Control smooths frame-paced audio dips below 60 fps.
// Enabled by default; set RYGT_AUDIO_DRC=0 to force raw fixed-rate queueing.
static bool audioDrcEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("RYGT_AUDIO_DRC");
        return value == nullptr || value[0] != '0' || value[1] != '\0';
    }();
    return enabled;
}

static AudioOutDrcFormat drcFormatForSdl(SDL_AudioFormat fmt) {
    if (fmt == AUDIO_F32SYS) return AudioOutDrcFormat::F32;
    if (fmt == AUDIO_S16SYS) return AudioOutDrcFormat::S16;
    return AudioOutDrcFormat::Unsupported;
}

// FIX-RT-176: recover the main audio device if Windows/HDMI/Bluetooth stopped or disconnected it,
// or if no playback device was available when the port was opened.
static void ensureDevice(Port& port) {
    if (port.type == PORT_TYPE_VIBRATION || port.pad.device != 0) {
        return;
    }
    const std::uint64_t now = sceKernelGetProcessTime();
    if (port.device != 0 && SDL_GetAudioDeviceStatus(port.device) == SDL_AUDIO_STOPPED) {
        std::fprintf(stderr, "[audioout] FIX-RT-176 port %d: main audio device stopped, reopening\n",
                     portIndex(port) + 1);
        closeDevice(port);
        if (!openDevice(port)) {
            port.nextDeviceProbe = now + DEVICE_PROBE_INTERVAL_US;
        }
        return;
    }
    if (port.device == 0 && now >= port.nextDeviceProbe) {
        port.nextDeviceProbe = now + DEVICE_PROBE_INTERVAL_US;
        if (openDevice(port)) {
            std::fprintf(stderr, "[audioout] FIX-RT-176 port %d: main audio device reopened (device %u)\n",
                         portIndex(port) + 1, static_cast<unsigned>(port.device));
        }
    }
}

// RYGT_PAD_SPEAKER: 0 leaves the controller speaker's sounds in the main output, otherwise their
// volume on the controller in percent (100 when unset).
static int padSpeakerPercent() {
    static const int percent = [] {
        const char* value = std::getenv("RYGT_PAD_SPEAKER");
        return value != nullptr && *value != '\0' ? std::clamp(std::atoi(value), 0, PAD_VOLUME_MAX) : 100;
    }();
    return percent;
}

static void closePadCard(Port& port) {
    if (port.pad.device == 0) return;
    if (sdlAudioReady()) {
        SDL_ClearQueuedAudio(port.pad.device);
        SDL_CloseAudioDevice(port.pad.device);
    }
    port.pad = {};
    std::lock_guard<std::mutex> lock(g_padRouteMutex);
    g_padRoute.Close();
}

// Follows the controller being plugged in and pulled out.
static bool updatePadCard(Port& port) {
    if (port.type != PORT_TYPE_PADSPK || port.channels > 2 || port.freq != PAD_SAMPLE_RATE || padSpeakerPercent() == 0) return false;
    const std::uint64_t now = sceKernelGetProcessTime();
    if (port.pad.device != 0 && SDL_GetAudioDeviceStatus(port.pad.device) == SDL_AUDIO_STOPPED) {
        std::fprintf(stderr, "[audioout] the controller's sound card went away: its speaker's sounds play in the main output\n");
        closePadCard(port);
        port.drc.Reset();
        port.nextPadProbe = now + PAD_PROBE_INTERVAL_US;
    }
    if (port.pad.device == 0 && now >= port.nextPadProbe && ensureSdlAudio()) {
        port.nextPadProbe = now + PAD_PROBE_INTERVAL_US;
        port.pad = OpenPadSoundCard(PAD_DEVICE_SAMPLES);
        if (port.pad.device != 0) {
            if (port.device != 0) SDL_ClearQueuedAudio(port.device);
            port.drc.Reset();
            std::fprintf(stderr, "[audioout] FEAT-RT-174 the controller speaker's sounds play on '%s'\n", port.pad.name.c_str());
        }
    }
    if (port.pad.device != 0 && now >= port.nextPadRoute) {
        port.nextPadRoute = now + PAD_PROBE_INTERVAL_US;
        std::lock_guard<std::mutex> lock(g_padRouteMutex);
        g_padRoute.Update();
    }
    return port.pad.device != 0;
}

// Whether queueAudio waits for this port's sound card, which is what paces the game.
static bool pacedByDevice(const Port& port) {
    return port.device != 0 && port.pad.device == 0;
}

// Never waits: the port plays beside the main output, whose device paces the game, and the two
// sound cards' clocks drift apart.
static void queuePadSpeaker(Port& port, const void* data) {
    const std::uint32_t channels = static_cast<std::uint32_t>(port.channels);
    const float gain = static_cast<float>(padSpeakerPercent()) / 100.0f;
    const float volume[2] = {gain * port.volume[0] / DEFAULT_VOLUME, gain * port.volume[channels - 1] / DEFAULT_VOLUME};
    port.padMix.assign(static_cast<std::size_t>(port.samplesNum) * AUDIO_OUT2_PAD_CHANNELS, 0.0f);
    for (std::uint32_t frame = 0; frame < port.samplesNum; frame++) {
        float in[2] = {};
        for (std::uint32_t c = 0; c < channels; c++) {
            const std::size_t index = static_cast<std::size_t>(frame) * channels + c;
            in[c] = formatIsFloat(port.format) ? static_cast<const float*>(data)[index]
                                               : static_cast<float>(static_cast<const std::int16_t*>(data)[index]) / 32768.0f;
        }
        AudioOut2AccumulatePadFrame(AudioOut2Route::PadSpeaker, in, channels, volume, &port.padMix[static_cast<std::size_t>(frame) * AUDIO_OUT2_PAD_CHANNELS]);
    }
    AudioOut2FinishPadMix(port.padMix.data(), port.samplesNum);
    port.padFrames.resize(static_cast<std::size_t>(port.samplesNum) * port.pad.layout.channels);
    AudioOut2WritePadFrames(port.padMix.data(), port.pad.layout, port.padFrames.data(), port.samplesNum);

    const std::uint32_t bytesPerMs = PAD_SAMPLE_RATE / 1000 * port.pad.layout.channels * sizeof(float);
    const std::uint32_t queued = SDL_GetQueuedAudioSize(port.pad.device);
    if (queued > PAD_MAX_QUEUED_MS * bytesPerMs) return;
    if (queued == 0) {
        const std::size_t silenceSamples = static_cast<std::size_t>(PAD_CUSHION_MS) * bytesPerMs / sizeof(float);
        if (port.padSilence.size() != silenceSamples) {
            port.padSilence.assign(silenceSamples, 0.0f);
        }
        SDL_QueueAudio(port.pad.device, port.padSilence.data(), PAD_CUSHION_MS * bytesPerMs);
    }
    SDL_QueueAudio(port.pad.device, port.padFrames.data(), static_cast<Uint32>(port.padFrames.size() * sizeof(float)));
}

static constexpr std::uint32_t STD_8CH_MAP[8] = {0, 1, 2, 3, 6, 7, 4, 5};

static const void* prepareBuffer(const Port& port, const void* data, std::vector<std::uint8_t>& buf) {
    const auto frames = port.samplesNum;
    const auto ch = static_cast<std::uint32_t>(port.channels);
    const auto bps = bytesPerSample(port.format);
    const auto size = frames * ch * bps;

    bool volumeChanged = false;
    for (std::uint32_t i = 0; i < ch; i++) {
        if (port.volume[i] != DEFAULT_VOLUME) {
            volumeChanged = true;
            break;
        }
    }

    if (!volumeChanged && !formatIsStd(port.format)) {
        return data;
    }

    buf.resize(size);
    const bool isStd = formatIsStd(port.format) && ch == 8;

    if (formatIsFloat(port.format)) {
        auto* dst = reinterpret_cast<float*>(buf.data());
        const auto* src = static_cast<const float*>(data);
        for (std::uint32_t fr = 0; fr < frames; fr++) {
            for (std::uint32_t c = 0; c < ch; c++) {
                const auto srcCh = isStd ? STD_8CH_MAP[c] : c;
                dst[fr * ch + c] = src[fr * ch + srcCh] *
                    (static_cast<float>(port.volume[c]) / static_cast<float>(DEFAULT_VOLUME));
            }
        }
    } else {
        auto* dst = reinterpret_cast<std::int16_t*>(buf.data());
        const auto* src = static_cast<const std::int16_t*>(data);
        for (std::uint32_t fr = 0; fr < frames; fr++) {
            for (std::uint32_t c = 0; c < ch; c++) {
                const auto srcCh = isStd ? STD_8CH_MAP[c] : c;
                std::int64_t s = static_cast<std::int64_t>(src[fr * ch + srcCh]) *
                    port.volume[c] / DEFAULT_VOLUME;
                s = std::clamp(s,
                    static_cast<std::int64_t>(std::numeric_limits<std::int16_t>::min()),
                    static_cast<std::int64_t>(std::numeric_limits<std::int16_t>::max()));
                dst[fr * ch + c] = static_cast<std::int16_t>(s);
            }
        }
    }
    return buf.data();
}

static std::uint64_t wallTimeUs() {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(now).count());
}

// FIX-RT-176: raise the calling thread pushing PORT_TYPE_MAIN to THREAD_PRIORITY_HIGHEST on Windows
// so CPU-heavy game/renderer threads (e.g. Job#0 at ABOVE_NORMAL on the same P-cores) do not
// preempt the real-time audio mixer.
static void boostAudioThreadPriority() {
#ifdef _WIN32
    thread_local bool boosted = false;
    if (!boosted) {
        boosted = true;
        SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);
    }
#endif
}

static bool audioTraceEnabled() {
    static const bool trace = std::getenv("APS5_TRACE_AUDIOOUT") != nullptr;
    return trace;
}

// APS5_TRACE_AUDIOOUT: how loud each port is, plus queue/underrun/gap stats when tracing is on.
static void traceLevel(Port& port, const void* data) {
    if (!audioTraceEnabled() || data == nullptr) {
        return;
    }
    const std::uint64_t now = wallTimeUs();
    if (port.traceLastCallUs != 0 && now > port.traceLastCallUs) {
        port.traceMaxGapUs = std::max(port.traceMaxGapUs, now - port.traceLastCallUs);
    }
    port.traceLastCallUs = now;
    const std::size_t samples = static_cast<std::size_t>(port.samplesNum) * port.channels;
    const bool isFloat = port.format == Format::F32Mono || port.format == Format::F32Stereo ||
                         port.format == Format::F32_8Ch || port.format == Format::F32_8ChStd;
    for (std::size_t i = 0; i < samples; ++i) {
        const float value = isFloat ? static_cast<const float*>(data)[i]
                                    : static_cast<const std::int16_t*>(data)[i] / 32768.0f;
        port.tracePeak = std::max(port.tracePeak, value < 0 ? -value : value);
    }
    if (++port.traceBlocks % 200 == 0) {
        const std::uint32_t outFrameBytes = port.spec.channels != 0
            ? static_cast<std::uint32_t>(port.spec.channels) * (SDL_AUDIO_BITSIZE(port.spec.format) / 8u)
            : 0u;
        const double bytesPerMs = (port.spec.freq > 0 && outFrameBytes > 0)
            ? (static_cast<double>(port.spec.freq) * outFrameBytes) / 1000.0
            : 0.0;
        const double minQMs = (bytesPerMs > 0.0 && port.traceMinQueuedBytes != std::numeric_limits<std::uint32_t>::max())
            ? static_cast<double>(port.traceMinQueuedBytes) / bytesPerMs
            : -1.0;
        std::fprintf(stderr,
                     "[audioout] port %d (type %d): peak %.4f, underruns %u, minQ %.1f ms, maxGap %.1f ms over the last 200 blocks\n",
                     portIndex(port) + 1, port.type, port.tracePeak, port.traceUnderruns,
                     minQMs, static_cast<double>(port.traceMaxGapUs) / 1000.0);
        port.tracePeak = 0.0f;
        port.traceUnderruns = 0;
        port.traceMinQueuedBytes = std::numeric_limits<std::uint32_t>::max();
        port.traceMaxGapUs = 0;
    }
}

static void queueAudio(Port& port, const void* data, bool paceDevice) {
    if (data != nullptr && updatePadCard(port)) {
        queuePadSpeaker(port, data);
        return;
    }
    // Without an SDL device there is nothing to queue: the callers already sleep for the block's
    // duration so the game's timing holds. A null pointer is the documented way to wait until the
    // port's queued audio has been output (sceAudioOutOutput(handle, NULL)); it queues nothing.
    if (port.device == 0) return;
    if (data == nullptr) {
        const std::uint64_t waitStart = sceKernelGetProcessTime();
        while (SDL_GetQueuedAudioSize(port.device) > 0) {
            if (SDL_GetAudioDeviceStatus(port.device) == SDL_AUDIO_STOPPED) {
                closeDevice(port);
                port.nextDeviceProbe = sceKernelGetProcessTime() + DEVICE_PROBE_INTERVAL_US;
                break;
            }
            if (sceKernelGetProcessTime() - waitStart > DRAIN_TIMEOUT_US) {
                SDL_ClearQueuedAudio(port.device);
                port.drc.Reset();
                break;
            }
            struct timespec req{};
            req.tv_sec = 0;
            req.tv_nsec = static_cast<long>(DRAIN_SLEEP_US * 1000ULL);
            nanosleep(&req, nullptr);
        }
        port.drc.Reset();
        return;
    }

    const void* prepared = prepareBuffer(port, data, port.prepareBuf);
    const std::uint32_t preparedSize = port.samplesNum *
        static_cast<std::uint32_t>(port.channels) * bytesPerSample(port.format);

    const void* queueData = prepared;
    std::uint32_t queueSize = preparedSize;

    if (port.cvtNeeded) {
        SDL_AudioCVT cvt = port.baseCvt;
        const std::size_t convertBytes = static_cast<std::size_t>(preparedSize) *
            static_cast<std::size_t>(cvt.len_mult);
        if (port.convertBuf.size() < convertBytes) {
            port.convertBuf.resize(convertBytes);
        }
        std::memcpy(port.convertBuf.data(), prepared, preparedSize);
        cvt.buf = port.convertBuf.data();
        cvt.len = static_cast<int>(preparedSize);
        if (SDL_ConvertAudio(&cvt) < 0) {
            std::fprintf(stderr, "[audioout] FIX-RT-176 port %d: SDL_ConvertAudio failed: %s\n",
                         portIndex(port) + 1, SDL_GetError());
            return;
        }
        queueData = cvt.buf;
        queueSize = static_cast<std::uint32_t>(cvt.len_cvt);
    }

    const std::uint32_t minQueued = AudioOutMinQueuedBytes(
        port.samplesNum, port.freq, queueSize, TARGET_LATENCY_US);
    const std::uint32_t initialQueued = SDL_GetQueuedAudioSize(port.device);

    // FIX-RT-176: in multi-port sceAudioOutOutputs batches, only the primary port paces the game.
    // Secondary ports (e.g. silent pad speaker or audio3d ports on separate SDL devices) must not
    // block the main audio port when their WASAPI clocks drift slightly ahead, while still
    // recovering non-blockingly if their SDL queue stops draining over DRAIN_TIMEOUT_US.
    if (!paceDevice) {
        if (initialQueued > minQueued * 2u) {
            const std::uint64_t nowWall = wallTimeUs();
            if (port.secondaryStallStartUs == 0 || initialQueued < port.secondaryStallQueued) {
                port.secondaryStallStartUs = nowWall;
                port.secondaryStallQueued = initialQueued;
            } else if (nowWall - port.secondaryStallStartUs > DRAIN_TIMEOUT_US) {
                const bool stopped = SDL_GetAudioDeviceStatus(port.device) == SDL_AUDIO_STOPPED;
                const std::uint32_t trackedQueued = port.secondaryStallQueued;
                port.secondaryStallStartUs = 0;
                port.secondaryStallQueued = 0;
                if (stopped || AudioOutDrainStalled(trackedQueued, initialQueued)) {
                    const std::uint64_t now = sceKernelGetProcessTime();
                    std::fprintf(stderr,
                                 "[audioout] FIX-RT-176 port %d: secondary audio device %s (queued %u bytes over 200 ms), reopening\n",
                                 portIndex(port) + 1, stopped ? "stopped" : "stalled", initialQueued);
                    closeDevice(port);
                    if (now >= port.nextDeviceProbe) {
                        port.nextDeviceProbe = now + DEVICE_PROBE_INTERVAL_US;
                        openDevice(port);
                    }
                    return;
                }
                SDL_ClearQueuedAudio(port.device);
                port.drc.Reset();
            }
            return;
        }
        port.secondaryStallStartUs = 0;
        port.secondaryStallQueued = 0;
    } else {
        const std::uint64_t waitStart = sceKernelGetProcessTime();

        while (SDL_GetQueuedAudioSize(port.device) > minQueued) {
            if (sceKernelGetProcessTime() - waitStart > DRAIN_TIMEOUT_US) {
                const std::uint32_t finalQueued = SDL_GetQueuedAudioSize(port.device);
                const bool stopped = SDL_GetAudioDeviceStatus(port.device) == SDL_AUDIO_STOPPED;
                if (stopped || AudioOutDrainStalled(initialQueued, finalQueued)) {
                    const std::uint64_t now = sceKernelGetProcessTime();
                    std::fprintf(stderr,
                                 "[audioout] FIX-RT-176 port %d: main audio device %s (queued %u -> %u bytes over 200 ms), reopening\n",
                                 portIndex(port) + 1, stopped ? "stopped" : "stalled", initialQueued, finalQueued);
                    closeDevice(port);
                    if (now >= port.nextDeviceProbe) {
                        port.nextDeviceProbe = now + DEVICE_PROBE_INTERVAL_US;
                        openDevice(port);
                    }
                    // Drop this single block so the next block converts for the newly opened spec.
                    return;
                }
                SDL_ClearQueuedAudio(port.device);
                port.drc.Reset();
                break;
            }
            struct timespec req{};
            req.tv_sec = 0;
            req.tv_nsec = static_cast<long>(DRAIN_SLEEP_US * 1000ULL);
            nanosleep(&req, nullptr);
        }
    }

    // FIX-RT-176: prime a small silence cushion on start or after an isolated underrun (rate-limited
    // so sustained slow periods never inject repeated silence gaps).
    const std::uint32_t queuedBeforePush = SDL_GetQueuedAudioSize(port.device);
    if (audioTraceEnabled()) {
        if (port.traceHasQueued && queuedBeforePush == 0) {
            ++port.traceUnderruns;
        }
        port.traceMinQueuedBytes = std::min(port.traceMinQueuedBytes, queuedBeforePush);
        port.traceHasQueued = true;
    }
    if (queuedBeforePush == 0) {
        const std::uint64_t nowWall = wallTimeUs();
        if (AudioOutShouldPrimeCushion(nowWall, port.lastCushionUs, CUSHION_COOLDOWN_US)) {
            const std::uint32_t outputFrameBytes =
                static_cast<std::uint32_t>(port.spec.channels) * (SDL_AUDIO_BITSIZE(port.spec.format) / 8u);
            const std::uint32_t cushionBytes = AudioOutUnderrunCushionBytes(minQueued, outputFrameBytes);
            if (cushionBytes > 0) {
                if (port.silenceBuf.size() != cushionBytes) {
                    port.silenceBuf.assign(cushionBytes, port.spec.silence);
                }
                SDL_QueueAudio(port.device, port.silenceBuf.data(), cushionBytes);
                port.lastCushionUs = nowWall;
            }
        }
    }

    if (audioDrcEnabled()) {
        const AudioOutDrcOutput drcOut = port.drc.Process(
            queueData,
            queueSize,
            drcFormatForSdl(port.spec.format),
            static_cast<std::uint32_t>(port.spec.channels),
            queuedBeforePush,
            minQueued);
        queueData = drcOut.data;
        queueSize = drcOut.bytes;
    }

    if (SDL_QueueAudio(port.device, queueData, queueSize) < 0) {
        std::fprintf(stderr, "[audioout] FIX-RT-176 port %d: SDL_QueueAudio failed (%s), resetting device\n",
                     portIndex(port) + 1, SDL_GetError());
        closeDevice(port);
        port.nextDeviceProbe = sceKernelGetProcessTime() + DEVICE_PROBE_INTERVAL_US;
    }
    // APS5_LOG_OUT("device=%u type=%d bytes=%u queued=%u", port.device, port.type, queueSize, SDL_GetQueuedAudioSize(port.device));
}

static bool portTypeValid(int type) {
    return (type >= PORT_TYPE_MAIN && type <= PORT_TYPE_PADSPK) ||
           type == PORT_TYPE_VIBRATION ||
           type == PORT_TYPE_AUDIO3D ||
           type == PORT_TYPE_AUX;
}

static Port* getPortSlot(int handle) {
    if (handle < 1 || handle > PORTS_MAX) {
        return nullptr;
    }
    return &g_ports[handle - 1];
}

extern "C" {

int APS5_VABI sceAudioOutDeviceIdOpen() {
    return 0;
}

int APS5_VABI sceAudioOutInit() {
    return 0;
}

int APS5_VABI sceAudioOutOpen(int userId, int type, int index, std::uint32_t len,
    std::uint32_t freq, std::uint32_t param) {
    (void)userId;
    if (!portTypeValid(type)) {
        return -2144993270;
    }
    if (len == 0) {
        return -2144993274;
    }
    if (freq == 0) {
        return -2144993272;
    }
    if (index != 0) {
        throw std::runtime_error("sceAudioOutOpen: index != 0 not supported");
    }

    Format format = Format::Unknown;
    switch (param & FORMAT_MASK) {
        case 0: format = Format::S16Mono; break;
        case 1: format = Format::S16Stereo; break;
        case 2: format = Format::S16_8Ch; break;
        case 3: format = Format::F32Mono; break;
        case 4: format = Format::F32Stereo; break;
        case 5: format = Format::F32_8Ch; break;
        case 6: format = Format::S16_8ChStd; break;
        case 7: format = Format::F32_8ChStd; break;
        default:
            throw std::runtime_error("sceAudioOutOpen: unknown format param");
    }

    std::lock_guard<std::mutex> openLock(g_openMutex);
    for (int i = 0; i < PORTS_MAX; i++) {
        if (g_ports[i].used.load(std::memory_order_acquire)) {
            continue;
        }
        std::lock_guard<std::mutex> portLock(g_ports[i].mutex);
        if (!g_ports[i].used.load(std::memory_order_relaxed)) {
            Port& port = g_ports[i];
            resetPortState(port);
            port.type = type;
            port.samplesNum = len;
            port.freq = freq;
            port.format = format;
            port.channels = channelsForFormat(format);
            port.lastOutputTime = 0;
            for (int c = 0; c < port.channels; c++) {
                port.volume[c] = DEFAULT_VOLUME;
            }
            if (type != PORT_TYPE_VIBRATION && !openDevice(port)) {
                port.nextDeviceProbe = sceKernelGetProcessTime() + DEVICE_PROBE_INTERVAL_US;
            }
            port.used.store(true, std::memory_order_release);
            if (audioTraceEnabled()) {
                std::fprintf(stderr,
                             "[audioout] port %d: type %d, %u samples at %u Hz, format %d, device %u (obtained %d Hz, fmt 0x%x, %u ch, %u samples, cvt=%d)\n",
                             i + 1, type, len, freq, static_cast<int>(format), static_cast<unsigned>(port.device),
                             port.spec.freq, static_cast<unsigned>(port.spec.format),
                             static_cast<unsigned>(port.spec.channels), static_cast<unsigned>(port.spec.samples),
                             port.cvtNeeded ? 1 : 0);
            }
            return i + 1;
        }
    }
    return -2144993275;
}

int APS5_VABI sceAudioOutClose(int handle) {
    Port* port = getPortSlot(handle);
    if (port == nullptr) {
        return -2144993277;
    }
    std::lock_guard<std::mutex> lock(port->mutex);
    if (!port->used.load(std::memory_order_relaxed)) {
        return -2144993277;
    }
    closePadCard(*port);
    closeDevice(*port);
    resetPortState(*port);
    return 0;
}

int APS5_VABI sceAudioOutOutput(int handle, const void* ptr) {
    Port* port = getPortSlot(handle);
    if (port == nullptr) {
        return -2144993277;
    }
    std::lock_guard<std::mutex> lock(port->mutex);
    if (!port->used.load(std::memory_order_relaxed)) {
        return -2144993277;
    }

    if (port->type == PORT_TYPE_MAIN) {
        boostAudioThreadPriority();
    }
    ensureDevice(*port);

    const std::uint64_t blockUs = (1000000ULL * port->samplesNum) / port->freq;
    const std::uint64_t now = sceKernelGetProcessTime();
    const std::uint64_t next = port->lastOutputTime + blockUs;
    if (next > now && !pacedByDevice(*port)) {
        const std::uint64_t waitUs = next - now;
        struct timespec req{};
        req.tv_sec = static_cast<time_t>(waitUs / 1000000ULL);
        req.tv_nsec = static_cast<long>((waitUs % 1000000ULL) * 1000ULL);
        nanosleep(&req, nullptr);
    }

    traceLevel(*port, ptr);
    queueAudio(*port, ptr, true);
    port->lastOutputTime = sceKernelGetProcessTime();
    return static_cast<int>(port->samplesNum);
}

int APS5_VABI sceAudioOutOutputs(AudioOutOutputParam* param, std::uint32_t num) {
    if (param == nullptr || num == 0) {
        return -2144993276;
    }

    std::array<int, AUDIO_OUT_PORTS_MAX> stackHandles{};
    std::array<const void*, AUDIO_OUT_PORTS_MAX> stackPtrs{};
    std::vector<int> heapHandles;
    std::vector<const void*> heapPtrs;
    const int* handleList = nullptr;
    const void* const* ptrList = nullptr;
    if (num <= AUDIO_OUT_PORTS_MAX) {
        for (std::uint32_t i = 0; i < num; i++) {
            stackHandles[i] = param[i].handle;
            stackPtrs[i] = param[i].ptr;
        }
        handleList = stackHandles.data();
        ptrList = stackPtrs.data();
    } else {
        heapHandles.resize(num);
        heapPtrs.resize(num);
        for (std::uint32_t i = 0; i < num; i++) {
            heapHandles[i] = param[i].handle;
            heapPtrs[i] = param[i].ptr;
        }
        handleList = heapHandles.data();
        ptrList = heapPtrs.data();
    }

    std::array<std::size_t, AUDIO_OUT_PORTS_MAX> lockOrder{};
    std::size_t lockCount = 0;
    if (!AudioOutCollectLockOrder(handleList, num, lockOrder, lockCount)) {
        return -2144993277;
    }

    std::array<std::unique_lock<std::mutex>, AUDIO_OUT_PORTS_MAX> locks;
    for (std::size_t i = 0; i < lockCount; i++) {
        locks[i] = std::unique_lock<std::mutex>(g_ports[lockOrder[i]].mutex);
        if (!g_ports[lockOrder[i]].used.load(std::memory_order_relaxed)) {
            return -2144993277;
        }
    }

    for (std::size_t i = 0; i < lockCount; i++) {
        ensureDevice(g_ports[lockOrder[i]]);
    }

    Port& first = g_ports[handleList[0] - 1];
    const std::uint64_t blockUs = (1000000ULL * first.samplesNum) / first.freq;
    const std::uint64_t now = sceKernelGetProcessTime();

    std::uint64_t maxWait = 0;
    for (std::uint32_t i = 0; i < num; i++) {
        Port& p = g_ports[handleList[i] - 1];
        const std::uint64_t next = p.lastOutputTime + blockUs;
        const std::uint64_t wait = next > now ? next - now : 0;
        if (wait > maxWait) {
            maxWait = wait;
        }
    }

    // Select a device-backed pacing port (preferring PORT_TYPE_MAIN); if none can pace via SDL,
    // fall back to timestamp pacing so no batch ever runs unpaced.
    int pacingHandle = 0;
    for (std::uint32_t i = 0; i < num; i++) {
        Port& p = g_ports[handleList[i] - 1];
        if (p.type == PORT_TYPE_MAIN) {
            boostAudioThreadPriority();
            if (pacedByDevice(p)) {
                pacingHandle = handleList[i];
                break;
            }
        } else if (pacingHandle == 0 && pacedByDevice(p)) {
            pacingHandle = handleList[i];
        }
    }

    if (maxWait != 0 && pacingHandle == 0) {
        struct timespec req{};
        req.tv_sec = static_cast<time_t>(maxWait / 1000000ULL);
        req.tv_nsec = static_cast<long>((maxWait % 1000000ULL) * 1000ULL);
        nanosleep(&req, nullptr);
    }

    for (std::uint32_t i = 0; i < num; i++) {
        Port& port = g_ports[handleList[i] - 1];
        traceLevel(port, ptrList[i]);
        queueAudio(port, ptrList[i], pacingHandle != 0 && handleList[i] == pacingHandle);
    }

    const std::uint64_t done = sceKernelGetProcessTime();
    for (std::uint32_t i = 0; i < num; i++) {
        g_ports[handleList[i] - 1].lastOutputTime = done;
    }

    return static_cast<int>(first.samplesNum);
}

int APS5_VABI sceAudioOutSetVolume(int handle, std::uint32_t flag, int* vol) {
    if (vol == nullptr) {
        return -2144993276;
    }
    Port* port = getPortSlot(handle);
    if (port == nullptr) {
        return -2144993277;
    }
    std::lock_guard<std::mutex> lock(port->mutex);
    if (!port->used.load(std::memory_order_relaxed)) {
        return -2144993277;
    }
    const bool isStd = formatIsStd(port->format);
    for (int i = 0; i < port->channels; i++, flag >>= 1u) {
        if ((flag & 1u) == 0) {
            continue;
        }
        int srcIdx = i;
        if (isStd) {
            if (i == 4) srcIdx = 6;
            else if (i == 5) srcIdx = 7;
            else if (i == 6) srcIdx = 4;
            else if (i == 7) srcIdx = 5;
        }
        port->volume[i] = vol[srcIdx];
    }
    return 0;
}

int APS5_VABI sceAudioOutGetPortState(int handle, AudioOutPortState* state) {
    if (state == nullptr) {
        return -2144993276;
    }
    Port* port = getPortSlot(handle);
    if (port == nullptr) {
        return -2144993277;
    }
    std::lock_guard<std::mutex> lock(port->mutex);
    if (!port->used.load(std::memory_order_relaxed)) {
        return -2144993277;
    }
    state->rerouteCounter = 0;
    state->volume = 127;
    state->flag = 0;
    state->activeState = 0;
    state->reserved[0] = 0;
    switch (port->type) {
        case PORT_TYPE_MAIN:
        case PORT_TYPE_BGM:
        case PORT_TYPE_AUDIO3D:
            state->output = 1;
            state->channel = static_cast<std::uint8_t>(port->channels > 2 ? 2 : port->channels);
            break;
        case PORT_TYPE_VOICE:
        case PORT_TYPE_PERSONAL:
            state->output = 0x40;
            state->channel = 1;
            break;
        case PORT_TYPE_PADSPK:
        case PORT_TYPE_VIBRATION:
            state->output = 4;
            state->channel = 1;
            break;
        case PORT_TYPE_AUX:
            state->output = 0x80;
            state->channel = 0;
            break;
        default:
            throw std::runtime_error("sceAudioOutGetPortState: unknown port type");
    }
    return 0;
}

int APS5_VABI sceAudioOutSetMixLevelPadSpk(void) {
 NotImplemented_nid_no_patch(__func__);
 return 0;
}

}
