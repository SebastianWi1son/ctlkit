#pragma once

#include "planning/trapezoid/core/contracts/constraints.hpp"

#include "planning/trapezoid/core/plan/profile_construction.hpp"
#include <cmath>
#include <cstdlib>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Trapezoid checks require finite-value checks"
#endif

namespace ctl::planning::trapezoid::check {

inline bool insufficient_braking_span(float start, float request,
                               const RateTrapezoidConstrains &constraints, float start_rate) {
    if (start_rate == 0.0f) { return false; }
    const float direction = start_rate > 0.0f ? 1.0f : -1.0f;
    const float residual_stop = detail::calculate_stop_residual(start, request,
        start_rate, constraints.max_accel_);
    // This bool predicate requires representable residual arithmetic.
    if (!std::isfinite(residual_stop)) { std::abort(); }
    return direction * (request - start) >= 0.0f && direction * residual_stop < 0.0f;
}

} // namespace ctl::planning::trapezoid::check
