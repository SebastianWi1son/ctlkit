#pragma once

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
    // Keep binary32 checkpoints across inlining/LTO and implicit FMA contraction.
    // Construction and later queries must reproduce the same phase endpoint.
    const volatile float span_rate = initial_rate * elapsed;
    const volatile float rate_half_change = 0.5f * accel * elapsed;
    const volatile float span_accel = rate_half_change * elapsed;
    return span_rate + span_accel;
}

// Signed acceleration must be nonzero.
[[nodiscard]] inline float span(RateChange change, float accel) {
    return (change.final_rate_ * change.final_rate_
        - change.initial_rate_ * change.initial_rate_) / (2.0f * accel);
}

[[nodiscard]] inline float rate_at(float initial_rate, float accel, float elapsed) {
    const volatile float rate_change = accel * elapsed;
    return initial_rate + rate_change;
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
