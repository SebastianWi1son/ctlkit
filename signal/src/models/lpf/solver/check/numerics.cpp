#include "signal/models/lpf/solver/check/numerics.hpp"
#include "signal/shared/numeric_predicates.hpp"

#include <cmath>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Signal checks require finite-value checks"
#endif

namespace ctl::signal::check {
namespace {

SignalError validate_step_inputs(float value_config, float value_input,
    float value_state, float dt) {
    const auto error_config = predicates::is_finite(value_config) ? SignalError::none : SignalError::invalid_configuration;
    if (error_config != SignalError::none) { return error_config; }
    const auto error_input = predicates::is_finite(value_input) ? SignalError::none : SignalError::invalid_input;
    if (error_input != SignalError::none) { return error_input; }
    const auto error_state = predicates::is_finite(value_state) ? SignalError::none : SignalError::invalid_state;
    if (error_state != SignalError::none) { return error_state; }
    return predicates::is_finite(dt) && dt > 0.0f ? SignalError::none : SignalError::invalid_dt;
}

} // namespace

SignalError validate_lpf_numerics(float time_constant, float value_raw,
    float value_previous, float dt) {
    const auto error = validate_step_inputs(time_constant, value_raw, value_previous, dt);
    if (error != SignalError::none) { return error; }
    const float time_denominator = time_constant + dt;
    if (!predicates::is_finite(time_denominator) || time_denominator <= 0.0f) {
        return SignalError::numerical_failure;
    }
    const float weight_input = dt / time_denominator;
    const float weight_state = 1.0f - weight_input;
    const float value_input_term = weight_input * value_raw;
    const float value_state_term = weight_state * value_previous;
    const float value_output = value_input_term + value_state_term;
    if (!predicates::is_finite(weight_input) || !predicates::is_finite(weight_state)
        || !predicates::is_finite(value_input_term) || !predicates::is_finite(value_state_term)) {
        return SignalError::numerical_failure;
    }
    return predicates::is_finite(value_output) ? SignalError::none : SignalError::numerical_failure;
}

} // namespace ctl::signal::check
