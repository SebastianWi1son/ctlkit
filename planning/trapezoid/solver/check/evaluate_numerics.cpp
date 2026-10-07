#include "planning/shared/numeric_predicates.hpp"
#include "evaluate_numerics.hpp"
#include "evaluate.hpp"

#include <cmath>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Trapezoid checks require finite-value checks"
#endif

namespace ctl::planning::trapezoid::check {

SolverError validate_phase_evaluation_numerics(const Phase &phase, float elapsed) {
    if (validate_elapsed(elapsed) != SolverError::none
        || validate_reference(phase.phase_start_) != SolverError::none) {
        return SolverError::numerical_failure;
    }
    const auto &reference = phase.phase_start_;
    // Preserve the core's left-to-right products; avoid an unused elapsed^2.
    const float span_rate = reference.rate_ * elapsed;
    const float accel_half = 0.5f * reference.accel_;
    const float rate_half_change = accel_half * elapsed;
    const float span_accel = rate_half_change * elapsed;
    const float span_total = span_rate + span_accel;
    const float value_final = reference.value_ + span_total;
    const float rate_change = reference.accel_ * elapsed;
    const float rate_final = reference.rate_ + rate_change;
    if (!predicates::is_finite(span_rate) || !predicates::is_finite(rate_half_change)
        || !predicates::is_finite(span_accel) || !predicates::is_finite(span_total)
        || !predicates::is_finite(value_final) || !predicates::is_finite(rate_change)
        || !predicates::is_finite(rate_final)) {
        return SolverError::numerical_failure;
    }
    return SolverError::none;
}

SolverError validate_profile_evaluation_numerics(const RateTrapezoidProfile &profile,
    float elapsed) {
    if (validate_elapsed(elapsed) != SolverError::none) {
        return SolverError::numerical_failure;
    }
    if (elapsed >= profile.duration_) {
        // The core returns the finite stored target without evaluating a phase.
        return SolverError::none;
    }
    for (unsigned int index = 0; index < 2; ++index) {
        const auto &phase = profile.phase_[index];
        if (elapsed < phase.duration_) {
            return validate_phase_evaluation_numerics(phase, elapsed);
        }
        elapsed -= phase.duration_;
    }
    return validate_phase_evaluation_numerics(profile.phase_[2], elapsed);
}

} // namespace ctl::planning::trapezoid::check
