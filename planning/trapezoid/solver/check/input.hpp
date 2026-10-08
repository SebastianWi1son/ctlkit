#pragma once

#include "planning/trapezoid/core/contracts/constraints.hpp"
#include "planning/trapezoid/solver/contracts/error.hpp"

#include "planning/shared/numeric_predicates.hpp"
#include <cmath>

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Trapezoid checks require finite-value checks"
#endif

namespace ctl::planning::trapezoid::check {

// Requires constraints that passed validate_constraints().

[[nodiscard]] inline SolverError validate_initial_state(float value, float rate, const RateTrapezoidConstrains &constraints) {
    if (!predicates::is_finite(value)
        || !predicates::is_finite(rate)
        || std::fabs(rate) > constraints.max_rate_) {
        return SolverError::invalid_initial_state;
    }
    return SolverError::none;
}

[[nodiscard]] inline SolverError validate_target(float target) {
    if (!predicates::is_finite(target)) {
        return SolverError::invalid_target;
    }

    return SolverError::none;
}

[[nodiscard]] inline SolverError validate_dt(float dt) {
    if (!predicates::is_finite(dt) || dt <= 0.0f) {
        return SolverError::invalid_dt;
    }

    return SolverError::none;
}
} // namespace ctl::planning::trapezoid::check
