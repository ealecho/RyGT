// FIX-RT-176: queue sizing, underrun cushion, wedged-drain detection and multi-port lock ordering
// for libSceAudioOut.
#include "prx/libSceAudioOut/src/AudioOutQueue.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace {

int failures = 0;

void ExpectTrue(bool condition, const char* expression, int line) {
    if (condition) return;
    std::printf("FAIL line %d: %s\n", line, expression);
    ++failures;
}

template <typename T>
void ExpectEq(T actual, T expected, const char* expression, int line) {
    if (actual == expected) return;
    std::printf("FAIL line %d: %s = %llu, expected %llu\n", line, expression,
                static_cast<unsigned long long>(actual),
                static_cast<unsigned long long>(expected));
    ++failures;
}

#define CHECK(cond) ExpectTrue((cond), #cond, __LINE__)
#define CHECK_EQ(actual, expected) ExpectEq((actual), (expected), #actual, __LINE__)

void TestQueueSizingAndCushion() {
    // GT7 main port: 512 frames at 48 kHz (10.667 ms), stereo float (8 bytes/frame -> 4096 bytes).
    const std::uint32_t minQueued = AudioOutMinQueuedBytes(512, 48000, 4096, 80000);
    CHECK_EQ(minQueued, 4096u * 8u);

    const std::uint32_t cushion = AudioOutUnderrunCushionBytes(minQueued, 8);
    CHECK_EQ(cushion, 8192u);
    CHECK(cushion % 8u == 0u);

    // Odd frame size (e.g. 3 channels * 2 bytes = 6 bytes): cushion stays frame-aligned.
    const std::uint32_t oddCushion = AudioOutUnderrunCushionBytes(1000, 6);
    CHECK_EQ(oddCushion, 246u);
    CHECK(oddCushion % 6u == 0u);

    // Zero frame size or tiny queue never divides by zero.
    CHECK_EQ(AudioOutUnderrunCushionBytes(1000, 0), 0u);
    CHECK_EQ(AudioOutUnderrunCushionBytes(4, 8), 0u);

    // Zero frequency falls back to 2 buffers.
    CHECK_EQ(AudioOutMinQueuedBytes(256, 0, 2048, 80000), 4096u);

    // Very small blocks clamp at 16 buffers.
    CHECK_EQ(AudioOutMinQueuedBytes(32, 48000, 256, 80000), 256u * 16u);

    // Underrun cushion priming is allowed on first block and rate-limited afterwards.
    CHECK(AudioOutShouldPrimeCushion(1000, 0, 2000000));
    CHECK(!AudioOutShouldPrimeCushion(1500000, 1000000, 2000000));
    CHECK(AudioOutShouldPrimeCushion(3000000, 1000000, 2000000));
}

void TestDrainStallDetection() {
    // Queue drained partially -> transient backpressure, not wedged.
    CHECK(!AudioOutDrainStalled(16384, 12288));
    // Queue drained completely -> not wedged.
    CHECK(!AudioOutDrainStalled(16384, 0));
    // Queue started empty -> not wedged.
    CHECK(!AudioOutDrainStalled(0, 0));
    // Queue consumed 0 bytes over the entire drain timeout -> wedged.
    CHECK(AudioOutDrainStalled(16384, 16384));
    // Queue somehow grew without draining -> wedged.
    CHECK(AudioOutDrainStalled(16384, 20480));
}

void TestLockOrdering() {
    std::array<std::size_t, AUDIO_OUT_PORTS_MAX> order{};
    std::size_t count = 0;

    // Out-of-order and duplicate handles become strictly ascending unique 0-based indices.
    const int mixed[] = {5, 2, 5, 1, 32, 2};
    CHECK(AudioOutCollectLockOrder(mixed, 6, order, count));
    CHECK_EQ(count, static_cast<std::size_t>(4));
    CHECK_EQ(order[0], static_cast<std::size_t>(0));
    CHECK_EQ(order[1], static_cast<std::size_t>(1));
    CHECK_EQ(order[2], static_cast<std::size_t>(4));
    CHECK_EQ(order[3], static_cast<std::size_t>(31));

    // Invalid handles are rejected.
    const int zeroHandle[] = {1, 0};
    CHECK(!AudioOutCollectLockOrder(zeroHandle, 2, order, count));
    const int negativeHandle[] = {-1};
    CHECK(!AudioOutCollectLockOrder(negativeHandle, 1, order, count));
    const int overflowHandle[] = {33};
    CHECK(!AudioOutCollectLockOrder(overflowHandle, 1, order, count));
    CHECK(!AudioOutCollectLockOrder(nullptr, 1, order, count));
    CHECK(!AudioOutCollectLockOrder(mixed, 0, order, count));
}

} // namespace

int main() {
    TestQueueSizingAndCushion();
    TestDrainStallDetection();
    TestLockOrdering();
    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    return 0;
}
