#include "signal/models/deadzone/solver/check/input.hpp"
#include "signal/shared/numeric_predicates.hpp"

#include <cmath>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Signal checks require finite-value checks"
#endif

namespace ctl::signal::check {

SignalError validate_deadzone_request(float range, float value_error) {
    const auto error_config = predicates::is_finite(range) ? SignalError::none : SignalError::invalid_configuration;
    if (error_config != SignalError::none) { return error_config; }
    // If fabs(error)<range, range>0 and the ratio is in [0,1]; otherwise
    // there is no division. Finite operands therefore imply finite output.
    return predicates::is_finite(value_error) ? SignalError::none : SignalError::invalid_input;
}

} // namespace ctl::signal::check
