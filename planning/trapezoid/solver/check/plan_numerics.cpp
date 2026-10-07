#include "planning/shared/numeric_predicates.hpp"
#include "plan_numerics.hpp"

#include <cmath>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Trapezoid checks require finite-value checks"
#endif

namespace ctl::planning::trapezoid::check {

SolverError validate_plan_base_numerics(float start, float target,
    const RateTrapezoidConstrains &constraints,
    float rate_initial) {

    const float span_target = target - start;
    if (!predicates::is_finite(span_target)) {
        return SolverError::numerical_failure;
    }

    // The stationary path does not evaluate the planning formulas.
    if (span_target == 0.0f && rate_initial == 0.0f) {
        return SolverError::none;
    }

    const float rate_initial_square = rate_initial * rate_initial;
    const float rate_max_square =
        constraints.max_rate_ * constraints.max_rate_;
    const float accel_twice = 2.0f * constraints.max_accel_;

    if (!predicates::is_finite(rate_initial_square)
        || !predicates::is_finite(rate_max_square)
        || !predicates::is_finite(accel_twice)
        || accel_twice <= 0.0f) {
        return SolverError::numerical_failure;
    }

    const float span_initial_brake = rate_initial_square / accel_twice;
    const float span_max_brake = rate_max_square / accel_twice;

    if (!predicates::is_finite(span_initial_brake)
        || !predicates::is_finite(span_max_brake)
        || (rate_initial != 0.0f && span_initial_brake == 0.0f)
        || span_max_brake <= 0.0f) {
        return SolverError::numerical_failure;
    }

    const float span_accel =
        (rate_max_square - rate_initial_square) / accel_twice;
    const float span_full_rate = span_accel + span_max_brake;

    if (!predicates::is_finite(span_accel)
        || !predicates::is_finite(span_full_rate)) {
        return SolverError::numerical_failure;
    }

    return SolverError::none;
}

} // namespace ctl::planning::trapezoid::check
