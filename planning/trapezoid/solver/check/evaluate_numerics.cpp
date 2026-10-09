#include "planning/shared/numeric_predicates.hpp"
#include "evaluate_numerics.hpp"
#include "evaluate.hpp"
#include "planning/trapezoid/core/math/math.hpp"

#include <cmath>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Trapezoid checks require finite-value checks"
#endif

namespace ctl::planning::trapezoid::check {

SolverError validate_phase_evaluation_numerics(const Phase &phase, float elapsed,
    ReferenceState *output) {
    if (validate_elapsed(elapsed) != SolverError::none
        || validate_reference(phase.phase_start_) != SolverError::none) { return SolverError::numerical_failure; }
    const auto &reference = phase.phase_start_;
    const float value_final = reference.value_ + math::span(reference.rate_, reference.accel_, elapsed);
    const float rate_final = math::rate_at(reference.rate_, reference.accel_, elapsed);
    // Finite inputs: a nonfinite intermediate propagates to these sums.
    // Opposite infinities add to NaN; they cannot become a finite result.
    if (!std::isfinite(value_final) || !std::isfinite(rate_final)) { return SolverError::numerical_failure; }
    if (output) { *output = elapsed == 0.0f ? reference
        : ReferenceState{value_final, rate_final, reference.accel_}; }
    return SolverError::none;
}

SolverError validate_profile_evaluation_numerics(const RateTrapezoidProfile &profile,
    float elapsed, ReferenceState *output) {
    if (validate_elapsed(elapsed) != SolverError::none) { return SolverError::numerical_failure; }
    if (elapsed >= profile.duration_) {
        // Structure prerequisite guarantees a finite stored target.
        if (output) { *output = {profile.target_, 0.0f, 0.0f}; }
        return SolverError::none;
    }
    unsigned int index = 0;
    for (; index < 2; ++index) {
        const auto &phase = profile.phase_[index];
        if (elapsed < phase.duration_) { break; }
        elapsed -= phase.duration_;
    }
    return validate_phase_evaluation_numerics(profile.phase_[index], elapsed, output);
}

} // namespace ctl::planning::trapezoid::check
