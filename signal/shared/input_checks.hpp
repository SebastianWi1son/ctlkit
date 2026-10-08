#pragma once

#include "signal/shared/error.hpp"

#include "signal/shared/numeric_predicates.hpp"
#include <cmath>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Signal checks require finite-value checks"
#endif

namespace ctl::signal::check {

// Checks finite representation only; component-specific sign policy is separate.

[[nodiscard]] inline SignalError validate_configuration_finite(float value_config) {
    return predicates::is_finite(value_config) ? SignalError::none : SignalError::invalid_configuration;
}

[[nodiscard]] inline SignalError validate_input(float value_input) {
    return predicates::is_finite(value_input) ? SignalError::none : SignalError::invalid_input;
}

[[nodiscard]] inline SignalError validate_state(float value_state) {
    return predicates::is_finite(value_state) ? SignalError::none : SignalError::invalid_state;
}

[[nodiscard]] inline SignalError validate_dt(float dt) {
    return predicates::is_finite(dt) && dt > 0.0f ? SignalError::none : SignalError::invalid_dt;
}

[[nodiscard]] inline SignalError validate_output(float value_output) {
    return predicates::is_finite(value_output) ? SignalError::none : SignalError::numerical_failure;
}

} // namespace ctl::signal::check
