#pragma once

#include <cmath>

#include "signal/lpf/solver/check/configuration.hpp"
#include "signal/shared/error.hpp"

#include "signal/shared/numeric_predicates.hpp"

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Signal checks require finite-value checks"
#endif

namespace ctl::signal::lpf::check {

// Complete one-step validation; no prior configuration check is required.
[[nodiscard]] inline SignalError validate_step(float time_constant,
                                               float value_raw,
                                               float value_previous, float dt) {

    const auto error_configuration = validate_configuration(time_constant);
    if (error_configuration != SignalError::none) { return error_configuration; }
    if (!std::isfinite(value_raw)) { return SignalError::invalid_input; }
    if (!std::isfinite(value_previous)) { return SignalError::invalid_state; }
    if (!std::isfinite(dt) || dt <= 0.0f) { return SignalError::invalid_dt; }

    const float time_denominator = time_constant + dt;
    if (!std::isfinite(time_denominator)
        || time_denominator <= 0.0f) { return SignalError::numerical_failure; }

    const float weight_input = dt / time_denominator;
    const float weight_state = 1.0f - weight_input;
    const float value_input_term = weight_input * value_raw;
    const float value_state_term = weight_state * value_previous;
    const float value_output = value_input_term + value_state_term;

    if (!std::isfinite(weight_input)
        || !std::isfinite(weight_state)
        || !std::isfinite(value_input_term)
        || !std::isfinite(value_state_term)
        || !std::isfinite(value_output)) { return SignalError::numerical_failure; }

    return SignalError::none;
}


} // namespace ctl::signal::lpf::check
