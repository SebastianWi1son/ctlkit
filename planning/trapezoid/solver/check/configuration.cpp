#include "planning/shared/numeric_predicates.hpp"
#include "configuration.hpp"

#include <cmath>

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Trapezoid checks require finite-value checks"
#endif

namespace ctl::planning::trapezoid::check {

SolverError validate_constraints(const RateTrapezoidConstrains &constraints) {
    if (!predicates::is_finite(constraints.max_rate_)
        || !predicates::is_finite(constraints.max_accel_)
        || constraints.max_rate_ <= 0.0f
        || constraints.max_accel_ <= 0.0f) {
        return SolverError::invalid_constraints;
    }
    return SolverError::none;
}

} // namespace ctl::planning::trapezoid::check
