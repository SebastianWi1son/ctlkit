#pragma once

#include "planning/trapezoid/core/math/numerics.hpp"

namespace ctl::planning::trapezoid::math {

struct RateChange {
    float initial_rate_;
    float final_rate_;
};

// Constant-rate span.
[[nodiscard]] inline float span(float rate, float elapsed) {
    return rate * elapsed;
}

// Constant-acceleration span.
[[nodiscard]] inline float span(float initial_rate, float accel, float elapsed) {
    return detail::numerics::span(initial_rate, accel, elapsed);
}

// Signed acceleration must be nonzero.
[[nodiscard]] inline float span(RateChange change, float accel) {
    return (change.final_rate_ * change.final_rate_
        - change.initial_rate_ * change.initial_rate_) / (2.0f * accel);
}

[[nodiscard]] inline float rate_at(float initial_rate, float accel, float elapsed) {
    return detail::numerics::rate_at(initial_rate, accel, elapsed);
}

// Constant rate must be nonzero.
[[nodiscard]] inline float duration(float total_span, float rate) {
    return total_span / rate;
}

// Signed acceleration must be nonzero.
[[nodiscard]] inline float duration(RateChange change, float accel) {
    return (change.final_rate_ - change.initial_rate_) / accel;
}

} // namespace ctl::planning::trapezoid::math
