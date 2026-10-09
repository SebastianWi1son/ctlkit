#pragma once

#include "planning/trapezoid/core/contracts/constraints.hpp"
#include "planning/trapezoid/solver/contracts/policy.hpp"
#include "planning/trapezoid/solver/contracts/error.hpp"
#include "planning/shared/numeric_predicates.hpp"

#include <cmath>

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Trapezoid checks require finite-value checks"
#endif

namespace ctl::planning::trapezoid::check {

[[nodiscard]] inline SolverError validate_constraints(const RateTrapezoidConstrains &constraints) {
    if (!std::isfinite(constraints.max_rate_)
        || !std::isfinite(constraints.max_accel_)
        || constraints.max_rate_ <= 0.0f
        || constraints.max_accel_ <= 0.0f) { return SolverError::invalid_constraints; }
    return SolverError::none;
}

[[nodiscard]] inline SolverError validate_policy(BrakingPolicy policy) {
    if (policy != BrakingPolicy::cross_and_return
        && policy != BrakingPolicy::bypass) { return SolverError::invalid_policy; }
    return SolverError::none;
}

}
