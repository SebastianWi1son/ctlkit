#pragma once

#include "planning/trapezoid/solver/contracts/error.hpp"
#include "planning/shared/numeric_predicates.hpp"

#include <cmath>

namespace ctl::planning::trapezoid::detail {

[[nodiscard]] inline SolverError advance_elapsed(float elapsed, float duration,
                                                 float dt, float &next_elapsed) {
    if (!std::isfinite(elapsed) || !std::isfinite(duration)
        || elapsed < 0.0f || duration < 0.0f
        || elapsed > duration) { return SolverError::numerical_failure; }

    if (!std::isfinite(dt) || dt <= 0.0f) { return SolverError::invalid_dt; }

    const float remaining = duration - elapsed;
    if (dt >= remaining) {
        next_elapsed = duration;
        return SolverError::none;
    }

    const float candidate = elapsed + dt;
    if (!std::isfinite(candidate)
        || candidate <= elapsed) { return SolverError::numerical_failure; }

    next_elapsed = candidate < duration ? candidate : duration;
    return SolverError::none;
}

}
