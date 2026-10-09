#include "profile_construction.hpp"
#include "planning/trapezoid/core/evaluate/phase_reference.hpp"
#include "planning/trapezoid/core/math/math.hpp"

#include <cmath>
#include <limits>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Trapezoid residual requires strict floating-point arithmetic"
#endif

namespace ctl::planning::trapezoid::detail {

namespace {

PlanSolution invalid_plan() {
    const float invalid = std::numeric_limits<float>::quiet_NaN();
    return {invalid, {invalid, invalid, invalid}, false};
}

} // namespace

PlanSolution calculate_plan(float value_start, float value_target,
                            float rate_initial, const RateTrapezoidConstrains &constraints) {
    if (value_start == value_target && rate_initial == 0.0f) { return {1.0f, {0.0f, 0.0f, 0.0f}, true}; }
    const float accel_max = constraints.max_accel_;
    const float rate_max = constraints.max_rate_;
    if (!std::isfinite(rate_max) || rate_max <= 0.0f
        || !std::isfinite(rate_initial) || std::fabs(rate_initial) > rate_max) { return invalid_plan(); }
    const float residual_stop = calculate_stop_residual(value_start, value_target,
        rate_initial, accel_max);
    if (!std::isfinite(residual_stop)) { return invalid_plan(); }
    const float direction = residual_stop >= 0.0f ? 1.0f : -1.0f;
    const float rate_directed = rate_initial * direction;
    const float residual_abs = std::fabs(residual_stop);
    const float rate_peak_square = rate_directed >= 0.0f
        ? std::fma(rate_directed, rate_directed, residual_abs) : residual_abs;
    const float rate_max_square = rate_max * rate_max;
    if (!std::isfinite(rate_peak_square) || rate_peak_square < 0.0f
        || (residual_abs != 0.0f && rate_peak_square == 0.0f)
        || !std::isfinite(rate_max_square) || rate_max_square <= 0.0f) { return invalid_plan(); }

    float duration_accel = 0.0f;
    float duration_cruise = 0.0f;
    float rate_peak = rate_max;
    if (rate_peak_square >= rate_max_square) {
        duration_accel = (rate_max - rate_directed) / accel_max;
    } else {
        rate_peak = std::sqrt(rate_peak_square);
        if (rate_directed >= 0.0f) {
            const float denominator = rate_peak + rate_directed;
            if (!std::isfinite(denominator) || denominator <= 0.0f) { return invalid_plan(); }
            duration_accel = (residual_abs / denominator) / accel_max;
            if (residual_abs != 0.0f && duration_accel == 0.0f) { return invalid_plan(); }
        } else {
            duration_accel = (rate_peak - rate_directed) / accel_max;
        }
    }
    // Use the same rounded rate primitive as profile construction.
    const auto evaluate_accel_end_rate = [&](float duration) {
        // Same rounded rate primitive as phase evaluation; no unused span.
        return direction * math::rate_at(rate_initial, direction * accel_max, duration);
    };
    const auto calculate_cruise_square = [&](float peak) {
        return rate_directed >= 0.0f
            ? std::fma(rate_directed - peak, rate_directed + peak, residual_abs)
            : std::fma(-peak, peak, residual_abs);
    };
    float rate_peak_actual = evaluate_accel_end_rate(duration_accel);
    if (rate_peak_square >= rate_max_square || rate_peak_actual > rate_max) {
        // Endpoint rate grows monotonically with nonnegative duration.
        // Before zero crossing, accept the prefix only for searching; a final
        // nonpositive peak is rejected below instead of used to divide cruise.
        const auto accepts_duration = [&](float duration) {
            const float peak = evaluate_accel_end_rate(duration);
            if (!std::isfinite(peak) || peak > rate_max) { return false; }
            if (peak <= 0.0f) { return true; }
            const float cruise_square = calculate_cruise_square(peak);
            return std::isfinite(cruise_square) && cruise_square >= 0.0f;
        };
        float duration_selected = 0.0f;
        if (!numerics::select_bounded_duration(duration_accel, accepts_duration, duration_selected)) { return invalid_plan(); }
        duration_accel = duration_selected;
        rate_peak_actual = evaluate_accel_end_rate(duration_accel);
        rate_peak = rate_peak_actual;
        if (!std::isfinite(rate_peak) || rate_peak <= 0.0f || rate_peak > rate_max) { return invalid_plan(); }
        const float cruise_square_actual = calculate_cruise_square(rate_peak);
        if (!std::isfinite(cruise_square_actual) || cruise_square_actual < 0.0f) { return invalid_plan(); }
        duration_cruise = (cruise_square_actual / rate_peak) / accel_max;
        if (cruise_square_actual != 0.0f && duration_cruise == 0.0f) { return invalid_plan(); }
    }
    const float duration_brake = rate_peak / accel_max;
    const float duration_total = duration_accel + duration_cruise + duration_brake;
    if (!std::isfinite(duration_accel) || duration_accel < 0.0f
        || !std::isfinite(duration_cruise) || duration_cruise < 0.0f
        || !std::isfinite(duration_brake) || duration_brake < 0.0f
        || (rate_peak != 0.0f && duration_brake == 0.0f)
        || !std::isfinite(duration_total) || duration_total <= 0.0f) { return invalid_plan(); }
    return {direction, {duration_accel, duration_cruise, duration_brake}, true};
}

namespace {

Phase construct_next_phase(const Phase &previous, float next_accel, float duration) {
    auto phase_start = previous.duration_ == 0.0f ? previous.phase_start_
        : evaluate_phase_reference(previous, previous.duration_);
    phase_start.accel_ = next_accel;
    return {phase_start, duration};
}

} // namespace

// Assemble the profile from its first reference and phase timing.
RateTrapezoidProfile construct_profile(float target,
                                       const ReferenceState &first_phase_start,
                                       const PhaseTiming &timing) {
    RateTrapezoidProfile profile;
    profile.target_ = target;
    profile.phase_[0] = {first_phase_start, timing.accel_time_};
    profile.phase_[1] = construct_next_phase(profile.phase_[0], 0.0f, timing.cruise_time_);
    profile.phase_[2] = construct_next_phase(profile.phase_[1], -first_phase_start.accel_, timing.brake_time_);
    profile.duration_ = timing.accel_time_ + timing.cruise_time_ + timing.brake_time_;
    return profile;
}


} // namespace ctl::planning::trapezoid::detail
