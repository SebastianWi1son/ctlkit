#pragma once

#include "pid/core/contracts/configuration.hpp"
#include "common/force_inline.hpp"

namespace ctl::pid::detail {


CTL_FORCE_INLINE float clamp_value(float value, const LimitRange &range) {
    if (!range.enabled_) { return value; }
    if (value > range.upper_) { return range.upper_; }
    if (value < range.lower_) { return range.lower_; }
    return value;
}

// Clamps only when the feature set has the range; without it the value passes through and the
// disabled range's enabled_ flag is not even read.
template <bool Enabled>
CTL_FORCE_INLINE float clamp_if(float value, const LimitRange &range) {
    if constexpr (Enabled) {
        return clamp_value(value, range);
    } else {
        static_cast<void>(range);
        return value;
    }
}

inline float absolute_value(float value) {
    return (value > 0.0f) ? value : -value;
}


}
