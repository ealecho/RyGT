#ifndef CORE_LIBS_PRX_LIBSCEAJM_NATIVE_SRC_AJMINPUTVIEW_HPP
#define CORE_LIBS_PRX_LIBSCEAJM_NATIVE_SRC_AJMINPUTVIEW_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include "SceTypes.hpp"

// PERF-RT-178: zero-copy single-buffer view and reusable scratch concatenation for AJM jobs.
struct AjmInputView {
    const std::uint8_t* data = nullptr;
    std::size_t size = 0;
    bool overflow = false;
};

inline AjmInputView AjmPrepareInput(
    const AjmBuffer* inputs,
    std::uint32_t inputCount,
    std::vector<std::uint8_t>& scratch,
    std::size_t tailPadding = 0) {
    if (inputs == nullptr || inputCount == 0) {
        return {};
    }
    if (inputCount == 1 && tailPadding == 0) {
        if (inputs[0].ptr == nullptr || inputs[0].size == 0) {
            return {};
        }
        return {static_cast<const std::uint8_t*>(inputs[0].ptr), inputs[0].size, false};
    }

    constexpr std::size_t kMaxSize = std::numeric_limits<std::size_t>::max();
    std::size_t total = 0;
    for (std::uint32_t i = 0; i < inputCount; ++i) {
        if (inputs[i].ptr != nullptr && inputs[i].size != 0) {
            if (inputs[i].size > kMaxSize - total) {
                return {nullptr, 0, true};
            }
            total += inputs[i].size;
        }
    }
    if (total == 0) {
        return {};
    }
    if (tailPadding > kMaxSize - total || total + tailPadding > scratch.max_size()) {
        return {nullptr, 0, true};
    }

    scratch.resize(total + tailPadding);
    std::size_t offset = 0;
    for (std::uint32_t i = 0; i < inputCount; ++i) {
        if (inputs[i].ptr != nullptr && inputs[i].size != 0) {
            std::memcpy(scratch.data() + offset, inputs[i].ptr, inputs[i].size);
            offset += inputs[i].size;
        }
    }
    if (tailPadding > 0) {
        std::memset(scratch.data() + total, 0, tailPadding);
    }
    return {scratch.data(), total, false};
}

#endif
