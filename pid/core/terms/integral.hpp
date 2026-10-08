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
    const bool accept_integral = tunings.thresh_i_sep_ <= 0.0f
        || detail::absolute_value(error) <= tunings.thresh_i_sep_;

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

}
