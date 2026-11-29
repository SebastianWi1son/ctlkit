#pragma once

#include "pid/core/contracts/step.hpp"
#include "pid/core/kernel.hpp"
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

// error and non_integral may be non-finite (see detail::step); history must be finite.
template <class Features>
inline bool calc_integral(const Config &configuration, const Coefficients &coefficients,
                          const History &previous, const StepInput &input, float error,
                          float non_integral, IntegralResult &result) {
    const auto &limits = configuration.limits_;
    const auto &tunings = configuration.tunings_;

    const float error_sum = error + previous.error_previous_;
    const float delta_integral = coefficients.integral_ * error_sum;
    const float integral_requested = previous.integral_ + delta_integral;
    // Covers error, error_sum and delta_integral: with a finite history, a non-finite one makes
    // integral_requested non-finite. Checked before the clamp, the separation threshold comparison
    // and the conditional selection, so an overflow is rejected even when this step's integral is not adopted.
    if (!std::isfinite(integral_requested)) { return false; }

    const float integral_limited = clamp_if<Features::integral_limit>(integral_requested, limits.i_range_);
    bool accept_integral = true;
    if constexpr (Features::integral_separation) { accept_integral = integral_allowed(tunings, previous, error); }

    // Integral separation takes precedence over conditional integration.
    bool blocked = false;
    if constexpr (Features::conditional_integration) {
        if (accept_integral && tunings.conditional_integration_) {
            bool limit_pos = input.limit_pos_;
            bool limit_neg = input.limit_neg_;
            const float base_output = non_integral + previous.integral_;
            // Compared with the output range below; a non-finite P, D or feedforward sum shows up here first.
            if (!std::isfinite(base_output)) { return false; }
            if constexpr (Features::output_limit) {
                if (limits.out_range_.enabled_) {
                    limit_pos = limit_pos || base_output >= limits.out_range_.upper_;
                    limit_neg = limit_neg || base_output <= limits.out_range_.lower_;
                }
            }
            blocked = (limit_pos && delta_integral > 0.0f)
                || (limit_neg && delta_integral < 0.0f);
        }
    } else {
        static_cast<void>(input);
        static_cast<void>(non_integral);
    }

    result.value_ = accept_integral && !blocked ? integral_limited : previous.integral_;
    result.is_frozen_ = !accept_integral;
    if constexpr (Features::integral_limit) {
        result.is_saturated_ = accept_integral && !blocked && integral_limited != integral_requested;
    }
    result.is_blocked_ = blocked;
    return true;
}

// Backward-Euler feedback is a convex correction towards the applied output.
// It affects next-step history; the current observation retains the I used for output.
// Requires a finite output_requested and integral, and output = output_requested clamped to the output range.
template <class Features>
inline bool calc_integral_feedback(const Config &configuration, const Coefficients &coefficients,
                                   float output_requested, float output, float integral,
                                   float &integral_next, Diagnostics *diagnostics = nullptr) {
    integral_next = integral;
    if (diagnostics != nullptr) { diagnostics->integral_feedback_ = 0.0f; }
    if constexpr (!Features::back_calculation) {
        static_cast<void>(configuration);
        static_cast<void>(coefficients);
        static_cast<void>(output_requested);
        static_cast<void>(output);
        return true;
    } else {
        if (configuration.tunings_.back_calculation_Tt_ <= 0.0f || output == output_requested) { return true; }
        // difference and correction are finite, so they are not checked: every enabled output range
        // contains zero, so output lies between zero and output_requested and |difference| is at most
        // |output_requested|; 0 <= back_calculation_ <= 1 because Tt > 0 and dt are finite and positive.
        const float difference = output - output_requested;
        const float correction = coefficients.back_calculation_ * difference;
        const float candidate = integral + correction;
        // candidate can still overflow (an integral near the float limit plus a correction of the same
        // sign), so it is checked before the clamp could hide it.
        if (!std::isfinite(candidate)) { return false; }
        integral_next = clamp_if<Features::integral_limit>(candidate, configuration.limits_.i_range_);
        if (diagnostics != nullptr) {
            diagnostics->integral_feedback_ = correction;
            diagnostics->feedback_saturated_ = integral_next != candidate;
        }
        return true;
    }
}

template <class Features>
inline CoreError calc_tracking_integral(const Config &configuration, const StepInput &input,
                                       float non_integral, float &integral) {
    const float candidate = input.tracking_output_ - non_integral;
    // Covers a non-finite P, D or feedforward sum on the tracking path, before the reachability comparisons.
    if (!std::isfinite(candidate)) { return CoreError::numerical_failure; }
    if (clamp_if<Features::output_limit>(input.tracking_output_, configuration.limits_.out_range_)
            != input.tracking_output_
        || clamp_if<Features::integral_limit>(candidate, configuration.limits_.i_range_) != candidate) {
        return CoreError::tracking_unreachable;
    }
    integral = candidate;
    return CoreError::none;
}

}
