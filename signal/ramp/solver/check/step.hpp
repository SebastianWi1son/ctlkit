#pragma once

#include <cmath>

#include "signal/ramp/solver/check/configuration.hpp"
#include "signal/shared/error.hpp"
#include "signal/shared/numeric_predicates.hpp"

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Signal checks require finite-value checks"
#endif

namespace ctl::signal::ramp::check {

// Complete one-step validation; no prior configuration check is required.
[[nodiscard]] inline SignalError validate_step(float rate_max,
                                               float value_command,
                                               float value_previous, float dt) {
    const auto error_configuration = validate_configuration(rate_max);
    if (error_configuration != SignalError::none) { return error_configuration; }
    if (!std::isfinite(value_command)) { return SignalError::invalid_input; }
    if (!std::isfinite(value_previous)) { return SignalError::invalid_state; }
    if (!std::isfinite(dt) || dt <= 0.0f) { return SignalError::invalid_dt; }

    const float span_step = rate_max * dt;
    if (!std::isfinite(span_step)) { return SignalError::numerical_failure; }

    const float value_upper = value_previous + span_step;
    if (!std::isfinite(value_upper)) { return SignalError::numerical_failure; }

    // 上限分支不计算下界，与原语的短路顺序一致。
    if (value_command > value_upper) { return SignalError::none; }

    const float value_lower = value_previous - span_step;
    if (!std::isfinite(value_lower)) { return SignalError::numerical_failure; }

    // 输出只可能是已确认有限的 command、upper 或 lower。
    return SignalError::none;
}

} // namespace ctl::signal::ramp::check
