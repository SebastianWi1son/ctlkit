#pragma once

#include "planning/trapezoid/core/contracts/constraints.hpp"
#include "planning/trapezoid/solver/contracts/policy.hpp"
#include "planning/trapezoid/solver/contracts/result.hpp"

#include "planning/trapezoid/solver/check/braking_span.hpp"
#include "planning/trapezoid/core/trapezoid.hpp"

namespace ctl::planning::trapezoid {

// Requires valid core inputs and a declared policy value.

[[nodiscard]] inline TargetDecision decide_target(float start, float request,
                             const RateTrapezoidConstrains &constraints,
                             float start_rate, BrakingPolicy policy) {
    if (policy == BrakingPolicy::bypass && check::insufficient_braking_span(start, request, constraints, start_rate)) {
        return {
            TargetMode::bypassed,
            TargetIssue::insufficient_braking_span,
            request,
            {}
        };
    }

    return {
        TargetMode::planned,
        TargetIssue::none,
        request,
        RateTrapezoidPlanner::plan_trajectory(start, request, constraints, start_rate)
    };
}

} // namespace ctl::planning::trapezoid
