#pragma once

#include "signal/shared/error.hpp"

#include "signal/shared/numeric_predicates.hpp"

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Signal checks require finite-value checks"
#endif

namespace ctl::signal::lpf::check {

// Requires nonnegative configuration sign; validates finite inputs/state and positive dt.
namespace detail {

[[nodiscard]] inline SignalError validate_step_inputs(float value_config,
                                                      float value_input,
                                                      float value_state, float dt) {

    if (!predicates::is_finite(value_config))     { return SignalError::invalid_configuration; }
    if (!predicates::is_finite(value_input))      { return SignalError::invalid_input; }
    if (!predicates::is_finite(value_state))      { return SignalError::invalid_state; }
    if (!predicates::is_finite(dt) || dt <= 0.0f) { return SignalError::invalid_dt; }
    return SignalError::none;
}

} // namespace detail

[[nodiscard]] inline SignalError validate_numerics(float time_constant,
                                                   float value_raw,
                                                   float value_previous, float dt) {

    const auto error = detail::validate_step_inputs(time_constant, value_raw, value_previous, dt);
    if (error != SignalError::none) { return error; }

    const float time_denominator = time_constant + dt;
    if (!predicates::is_finite(time_denominator)
        || time_denominator <= 0.0f) { return SignalError::numerical_failure; }

    const float weight_input = dt / time_denominator;
    const float weight_state = 1.0f - weight_input;
    const float value_input_term = weight_input * value_raw;
    const float value_state_term = weight_state * value_previous;
    const float value_output = value_input_term + value_state_term;

    if (!predicates::is_finite(weight_input)
        || !predicates::is_finite(weight_state)
        || !predicates::is_finite(value_input_term)
        || !predicates::is_finite(value_state_term)
        || !predicates::is_finite(value_output)) { return SignalError::numerical_failure; }

    return SignalError::none;
}


} // namespace ctl::signal::lpf::check
