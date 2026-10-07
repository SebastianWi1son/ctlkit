#include "planning/shared/numeric_predicates.hpp"
#include "plan_numerics.hpp"
#include "planning/models/trapezoid/planner/math/math.hpp"

#include <cmath>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Trapezoid checks require finite-value checks"
#endif

namespace ctl::planning::trapezoid::check {

SolverError validate_plan_timing_numerics(float start, float target,
    const RateTrapezoidConstrains &constraints, float rate_initial) {
    const float span_target = target - start;
    if (span_target == 0.0f && rate_initial == 0.0f) {
        return SolverError::none;
    }

    const float accel_stop = rate_initial > 0.0f
        ? -constraints.max_accel_ : constraints.max_accel_;
    const float span_stop = math::span({rate_initial, 0.0f}, accel_stop);
    const float direction = span_target >= span_stop ? 1.0f : -1.0f;
    const float span_directed = span_target * direction;
    const float rate_directed = rate_initial * direction;
    const float span_initial_brake = math::span({std::fabs(rate_directed), 0.0f},
        -constraints.max_accel_);
    const float span_full_rate = math::span({rate_directed, constraints.max_rate_},
        constraints.max_accel_) + math::span({constraints.max_rate_, 0.0f},
        -constraints.max_accel_);

    float rate_peak = constraints.max_rate_;
    float duration_cruise = 0.0f;
    if (span_directed < span_full_rate) {
        const float span_peak = span_directed + span_initial_brake;
        const float rate_peak_square = constraints.max_accel_ * span_peak;
        if (!predicates::is_finite(span_peak) || span_peak < 0.0f
            || !predicates::is_finite(rate_peak_square) || rate_peak_square < 0.0f
            || (span_peak != 0.0f && rate_peak_square == 0.0f)) {
            return SolverError::numerical_failure;
        }
        rate_peak = std::sqrt(rate_peak_square);
    } else {
        duration_cruise = math::duration(span_directed - span_full_rate,
            constraints.max_rate_);
    }

    const float duration_accel = math::duration({rate_directed, rate_peak},
        constraints.max_accel_);
    const float duration_brake = math::duration({rate_peak, 0.0f},
        -constraints.max_accel_);
    const float duration_total = duration_accel + duration_cruise + duration_brake;
    if (!predicates::is_finite(duration_accel) || duration_accel < 0.0f
        || !predicates::is_finite(duration_cruise) || duration_cruise < 0.0f
        || !predicates::is_finite(duration_brake) || duration_brake < 0.0f
        || !predicates::is_finite(duration_total) || duration_total <= 0.0f) {
        return SolverError::numerical_failure;
    }
    return SolverError::none;
}

} // namespace ctl::planning::trapezoid::check
