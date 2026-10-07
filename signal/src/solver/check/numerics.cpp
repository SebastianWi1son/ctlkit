#include "signal/solver/check/numerics.hpp"
#include "signal/solver/check/input.hpp"

#include <cmath>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Signal checks require finite-value checks"
#endif

namespace ctl::signal::check {
namespace {

SignalError validate_step_inputs(float value_config, float value_input,
    float value_state, float dt) {
    const auto error_config = validate_configuration_finite(value_config);
    if (error_config != SignalError::none) { return error_config; }
    const auto error_input = validate_input(value_input);
    if (error_input != SignalError::none) { return error_input; }
    const auto error_state = validate_state(value_state);
    if (error_state != SignalError::none) { return error_state; }
    return validate_dt(dt);
}

} // namespace

SignalError validate_lpf_numerics(float time_constant, float value_raw,
    float value_previous, float dt) {
    const auto error = validate_step_inputs(time_constant, value_raw, value_previous, dt);
    if (error != SignalError::none) { return error; }
    const float time_denominator = time_constant + dt;
    if (!std::isfinite(time_denominator) || time_denominator <= 0.0f) {
        return SignalError::numerical_failure;
    }
    const float weight_input = dt / time_denominator;
    const float weight_state = 1.0f - weight_input;
    const float value_input_term = weight_input * value_raw;
    const float value_state_term = weight_state * value_previous;
    const float value_output = value_input_term + value_state_term;
    if (!std::isfinite(weight_input) || !std::isfinite(weight_state)
        || !std::isfinite(value_input_term) || !std::isfinite(value_state_term)) {
        return SignalError::numerical_failure;
    }
    return validate_output(value_output);
}

SignalError validate_ramp_numerics(float rate_max, float value_command,
    float value_previous, float dt) {
    const auto error = validate_step_inputs(rate_max, value_command, value_previous, dt);
    if (error != SignalError::none) { return error; }
    const float span_step = rate_max * dt;
    if (!std::isfinite(span_step)) {
        return SignalError::numerical_failure;
    }
    const float value_upper = value_previous + span_step;
    if (!std::isfinite(value_upper)) {
        return SignalError::numerical_failure;
    }
    if (value_command > value_upper) {
        // The core never evaluates the lower bound on this branch.
        return SignalError::none;
    }
    const float value_lower = value_previous - span_step;
    if (!std::isfinite(value_lower)) {
        return SignalError::numerical_failure;
    }
    // Output is one of the finite command/upper/lower values.
    return SignalError::none;
}

SignalError validate_deadzone_request(float range, float value_error) {
    const auto error_config = validate_configuration_finite(range);
    if (error_config != SignalError::none) { return error_config; }
    // If fabs(error)<range, range>0 and the ratio is in [0,1]; otherwise
    // there is no division. Finite operands therefore imply finite output.
    return validate_input(value_error);
}

} // namespace ctl::signal::check
