#include "signal/models/ramp/solver/check/numerics.hpp"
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

SignalError validate_ramp_numerics(float rate_max, float value_command,
    float value_previous, float dt) {
    const auto error = validate_step_inputs(rate_max, value_command, value_previous, dt);
    if (error != SignalError::none) { return error; }
    const float span_step = rate_max * dt;
    if (!predicates::is_finite(span_step)) {
        return SignalError::numerical_failure;
    }
    const float value_upper = value_previous + span_step;
    if (!predicates::is_finite(value_upper)) {
        return SignalError::numerical_failure;
    }
    if (value_command > value_upper) {
        // The core never evaluates the lower bound on this branch.
        return SignalError::none;
    }
    const float value_lower = value_previous - span_step;
    if (!predicates::is_finite(value_lower)) {
        return SignalError::numerical_failure;
    }
    // Output is one of the finite command/upper/lower values.
    return SignalError::none;
}

} // namespace ctl::signal::check
