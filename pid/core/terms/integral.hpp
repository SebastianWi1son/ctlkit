#pragma once

#include "pid/core/contracts/step.hpp"
#include "pid/core/math/limits.hpp"
#include "common/numeric_predicates.hpp"

#include <cmath>

namespace ctl::pid::detail {

struct IntegralResult {
    float value_ = 0.0f;
    bool is_frozen_ = false;
    bool is_saturated_ = false;
    bool is_blocked_ = false;
};

// Requires checked tuning and finite error.
[[nodiscard]] inline bool integral_allowed(const Tunings &tunings, const History &previous, float error) {
    if (tunings.thresh_i_sep_ <= 0.0f) { return true; }
    const float threshold = tunings.i_sep_hysteresis_ && previous.integral_frozen_
        ? tunings.thresh_i_resume_ : tunings.thresh_i_sep_;
    return detail::absolute_value(error) <= threshold;
}

inline bool calc_integral(const Config &configuration, const History &previous,
                          const StepInput &input, float error, float non_integral,
                          IntegralResult &result) {
    const auto &gains = configuration.gains_;
    const auto &limits = configuration.limits_;
    const auto &tunings = configuration.tunings_;

    const float error_sum = error + previous.error_previous_;
    const float delta_integral = gains.ki_ * input.dt_ * 0.5f * error_sum;
    const float integral_requested = previous.integral_ + delta_integral;
    if (!std::isfinite(error_sum) || !std::isfinite(delta_integral)
        || !std::isfinite(integral_requested)) { return false; }

    const float integral_limited = detail::clamp_value(integral_requested, limits.i_range_);
    const bool accept_integral = integral_allowed(tunings, previous, error);

    // Integral separation takes precedence over conditional integration.
    bool blocked = false;
    if (accept_integral && tunings.conditional_integration_) {
        bool limit_pos = input.limit_pos_;
        bool limit_neg = input.limit_neg_;
        const float base_output = non_integral + previous.integral_;
        if (!std::isfinite(base_output)) { return false; }
        if (limits.out_range_.enabled_) {
            limit_pos = limit_pos || base_output >= limits.out_range_.upper_;
            limit_neg = limit_neg || base_output <= limits.out_range_.lower_;
        }
        blocked = (limit_pos && delta_integral > 0.0f)
            || (limit_neg && delta_integral < 0.0f);
    }

    result.value_ = accept_integral && !blocked ? integral_limited : previous.integral_;
    result.is_frozen_ = !accept_integral;
    result.is_saturated_ = accept_integral && !blocked && integral_limited != integral_requested;
    result.is_blocked_ = blocked;
    return true;
}

// Backward-Euler feedback is a convex correction towards the applied output.
// It affects next-step history; the current observation retains the I used for output.
inline bool calc_integral_feedback(const Config &configuration, const StepInput &input,
                                   float output_requested, float output, float integral,
                                   float &integral_next, Diagnostics *diagnostics = nullptr) {
    integral_next = integral;
    if (diagnostics != nullptr) { diagnostics->integral_feedback_ = 0.0f; }
    const float time_constant = configuration.tunings_.back_calculation_Tt_;
    if (time_constant <= 0.0f || output == output_requested) { return true; }
    const float difference = output - output_requested;
    const float denominator = time_constant + input.dt_;
    const float alpha = input.dt_ / denominator;
    const float correction = alpha * difference;
    const float candidate = integral + correction;
    if (!std::isfinite(difference) || !std::isfinite(denominator) || !std::isfinite(alpha)
        || !std::isfinite(correction) || !std::isfinite(candidate)) { return false; }
    integral_next = detail::clamp_value(candidate, configuration.limits_.i_range_);
    if (diagnostics != nullptr) {
        diagnostics->integral_feedback_ = correction;
        diagnostics->feedback_saturated_ = integral_next != candidate;
    }
    return true;
}

inline CoreError calc_tracking_integral(const Config &configuration, const StepInput &input,
                                       float non_integral, float &integral) {
    const float candidate = input.tracking_output_ - non_integral;
    if (!std::isfinite(candidate)) { return CoreError::numerical_failure; }
    if (detail::clamp_value(input.tracking_output_, configuration.limits_.out_range_) != input.tracking_output_
        || detail::clamp_value(candidate, configuration.limits_.i_range_) != candidate) {
        return CoreError::tracking_unreachable;
    }
    integral = candidate;
    return CoreError::none;
}

}
