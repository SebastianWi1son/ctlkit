#pragma once

#include "planning/trapezoid/core/contracts/constraints.hpp"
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
    if (!std::isfinite(elapsed) || elapsed < 0.0f) { return SolverError::numerical_failure; }
    return SolverError::none;
}

[[nodiscard]] inline SolverError validate_reference(const ReferenceState &reference) {
    if (!std::isfinite(reference.value_)
        || !std::isfinite(reference.rate_)
        || !std::isfinite(reference.accel_)) { return SolverError::numerical_failure; }
    return SolverError::none;
}

// 调用前要求约束已经检查。
// 接受的参考可以作为下一次重规划的初态。
[[nodiscard]] inline SolverError validate_reference_limits(const ReferenceState &reference,
                                                          const RateTrapezoidConstrains &constraints) {
    if (validate_reference(reference) != SolverError::none
        || std::fabs(reference.rate_) > constraints.max_rate_
        || std::fabs(reference.accel_) > constraints.max_accel_) { return SolverError::numerical_failure; }
    return SolverError::none;
}

}
