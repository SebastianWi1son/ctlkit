#include "target_decision.hpp"
#include "planning/models/trapezoid/solver/check/braking_span.hpp"
#include "planning/models/trapezoid/planner/planner.hpp"

namespace ctl::planning::trapezoid {

TargetDecision decide_target(float start, float request,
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
