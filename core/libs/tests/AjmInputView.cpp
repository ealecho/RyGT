// PERF-RT-178: unit tests for AjmPrepareInput zero-copy fast path, multi-buffer concatenation
// and FFmpeg tail padding.
#include "prx/libSceAjm.native/src/AjmInputView.hpp"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

int failures = 0;

void Expect(bool cond, const char* expr, int line) {
    if (cond) return;
    std::printf("FAIL line %d: %s\n", line, expr);
    ++failures;
}

#define CHECK(cond) Expect((cond), #cond, __LINE__)

void TestZeroCopySingleBuffer() {
    std::uint8_t payload[6] = {1, 2, 3, 4, 5, 6};
    AjmBuffer buf{payload, sizeof(payload)};
    std::vector<std::uint8_t> scratch;

    const auto view = AjmPrepareInput(&buf, 1, scratch, 0);
    CHECK(view.data == payload);
    CHECK(view.size == sizeof(payload));
    CHECK(scratch.empty());
}

void TestMultiBufferAndScratchReuse() {
    std::uint8_t a[3] = {10, 20, 30};
    std::uint8_t b[4] = {40, 50, 60, 70};
    AjmBuffer bufs[3] = {
        {a, sizeof(a)},
        {nullptr, 0},
        {b, sizeof(b)},
    };
    std::vector<std::uint8_t> scratch;
    scratch.reserve(64);
    const auto* initialCapPtr = scratch.data();

    const auto view = AjmPrepareInput(bufs, 3, scratch, 0);
    CHECK(view.size == 7);
    CHECK(view.data == scratch.data());
    CHECK(scratch.data() == initialCapPtr);
    const std::uint8_t expected[7] = {10, 20, 30, 40, 50, 60, 70};
    CHECK(std::memcmp(view.data, expected, sizeof(expected)) == 0);
}

void TestTailPaddingZeroed() {
    std::uint8_t payload[4] = {0xAA, 0xBB, 0xCC, 0xDD};
    AjmBuffer buf{payload, sizeof(payload)};
    std::vector<std::uint8_t> scratch(32, 0xFF);

    const auto view = AjmPrepareInput(&buf, 1, scratch, 16);
    CHECK(view.size == 4);
    CHECK(view.data == scratch.data());
    CHECK(scratch.size() == 20);
    CHECK(std::memcmp(view.data, payload, 4) == 0);
    for (std::size_t i = 4; i < 20; ++i) {
        CHECK(scratch[i] == 0);
    }
}

void TestEmptyInputs() {
    std::vector<std::uint8_t> scratch;
    CHECK(AjmPrepareInput(nullptr, 0, scratch).size == 0);
    AjmBuffer empty{nullptr, 0};
    CHECK(AjmPrepareInput(&empty, 1, scratch).size == 0);
    CHECK(AjmPrepareInput(&empty, 1, scratch, 8).size == 0);
}

}  // namespace

int main() {
    TestZeroCopySingleBuffer();
    TestMultiBufferAndScratchReuse();
    TestTailPaddingZeroed();
    TestEmptyInputs();
    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    return 0;
}
