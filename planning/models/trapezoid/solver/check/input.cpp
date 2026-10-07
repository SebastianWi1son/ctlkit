#include "input.hpp"

#include <cmath>

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Trapezoid checks require finite-value checks"
#endif

namespace ctl::planning::trapezoid::check {

SolverError validate_initial_state(float value, float rate, const RateTrapezoidConstrains &constraints) {
    if (!std::isfinite(value)
        || !std::isfinite(rate)
        || std::fabs(rate) > constraints.max_rate_) {
        return SolverError::invalid_initial_state;
    }
    return SolverError::none;
}

SolverError validate_target(float target) {
    if (!std::isfinite(target)) {
        return SolverError::invalid_target;
    }

    return SolverError::none;
}

SolverError validate_dt(float dt) {
    if (!std::isfinite(dt) || dt <= 0.0f) {
        return SolverError::invalid_dt;
    }

    return SolverError::none;
}
} // namespace ctl::planning::trapezoid::check
