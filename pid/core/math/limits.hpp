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

inline float absolute_value(float value) {
    return (value > 0.0f) ? value : -value;
}


}
