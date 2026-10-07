#include "signal/solver/check/input.hpp"

#include <cmath>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Signal checks require finite-value checks"
#endif

namespace ctl::signal::check {

SignalError validate_configuration_finite(float value_config) {
    return std::isfinite(value_config) ? SignalError::none : SignalError::invalid_configuration;
}

SignalError validate_input(float value_input) {
    return std::isfinite(value_input) ? SignalError::none : SignalError::invalid_input;
}

SignalError validate_state(float value_state) {
    return std::isfinite(value_state) ? SignalError::none : SignalError::invalid_state;
}

SignalError validate_dt(float dt) {
    return std::isfinite(dt) && dt > 0.0f ? SignalError::none : SignalError::invalid_dt;
}

SignalError validate_output(float value_output) {
    return std::isfinite(value_output) ? SignalError::none : SignalError::numerical_failure;
}

} // namespace ctl::signal::check
