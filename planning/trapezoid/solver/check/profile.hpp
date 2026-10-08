#pragma once

#include "planning/trapezoid/core/contracts/profile.hpp"
#include "planning/trapezoid/solver/contracts/error.hpp"

#include "planning/shared/numeric_predicates.hpp"
#include <cmath>

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Trapezoid checks require finite-value checks"
#endif

namespace ctl::planning::trapezoid::check {

// Checks stored fields and durations, not trajectory continuity.

[[nodiscard]] inline SolverError validate_profile_structure(const RateTrapezoidProfile &profile) {
    if (!std::isfinite(profile.target_)
        || !std::isfinite(profile.duration_)
        || profile.duration_ < 0.0f) { return SolverError::numerical_failure; }

    float duration_sum = 0.0f;
    for (const auto &phase : profile.phase_) {
        const auto &start = phase.phase_start_;
        if (!std::isfinite(start.value_)
            || !std::isfinite(start.rate_)
            || !std::isfinite(start.accel_)
            || !std::isfinite(phase.duration_)
            || phase.duration_ < 0.0f) { return SolverError::numerical_failure; }
        duration_sum += phase.duration_;
        if (!std::isfinite(duration_sum)) { return SolverError::numerical_failure; }
    }

    if (duration_sum != profile.duration_) { return SolverError::numerical_failure; }
    return SolverError::none;
}
} // namespace ctl::planning::trapezoid::check
