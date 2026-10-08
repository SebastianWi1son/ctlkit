#pragma once

#include "planning/trapezoid/core/contracts/reference_state.hpp"
#include "planning/trapezoid/solver/contracts/error.hpp"

#include "planning/shared/numeric_predicates.hpp"
#include <cmath>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Trapezoid checks require finite-value checks"
#endif

namespace ctl::planning::trapezoid::check {

[[nodiscard]] inline SolverError validate_elapsed(float elapsed) {
    if (!predicates::is_finite(elapsed) || elapsed < 0.0f) {
        return SolverError::numerical_failure;
    }

    return SolverError::none;
}

[[nodiscard]] inline SolverError validate_reference(const ReferenceState &reference) {
    if (!predicates::is_finite(reference.value_)
        || !predicates::is_finite(reference.rate_)
        || !predicates::is_finite(reference.accel_)) {
        return SolverError::numerical_failure;
    }

    return SolverError::none;
}

} // namespace ctl::planning::trapezoid::check
