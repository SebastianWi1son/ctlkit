#include "plan_numerics.hpp"
#include "planning/trapezoid/core/plan/profile_construction.hpp"

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Trapezoid checks require finite-value checks"
#endif

namespace ctl::planning::trapezoid::check {

SolverError validate_plan_timing_numerics(float start, float target,
    const RateTrapezoidConstrains &constraints, float rate_initial) {
    const auto solution = detail::calculate_plan(start, target, rate_initial, constraints);
    return solution.numerics_valid_ ? SolverError::none : SolverError::numerical_failure;
}

} // namespace ctl::planning::trapezoid::check
