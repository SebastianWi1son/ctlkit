#pragma once

#include "signal/deadzone/solver/check/configuration.hpp"

#include <cmath>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Signal checks require finite-value checks"
#endif

namespace ctl::signal::deadzone::check {

[[nodiscard]] inline SignalError validate_step(float range, float value_error) {
    const auto error_configuration = validate_configuration(range);
    if (error_configuration != SignalError::none) { return error_configuration; }
    // Inside the band, range>0 and fabs(error)/range<=1; outside it, no
    // division is evaluated. Finite operands imply finite output in both modes.
    return std::isfinite(value_error) ? SignalError::none : SignalError::invalid_input;
}

} // namespace ctl::signal::deadzone::check
