#include "planning/trapezoid/planner/trapezoid_planner.hpp"
#include "planning/trapezoid/core/math.hpp"

#include <cmath>

namespace ctl::planning::trapezoid {

namespace {

bool insufficient_braking_span(float start, float request,
                               const RateTrapezoidConstrains &constraints, float start_rate) {
    if (start_rate == 0.0f) { return false; }

    const float direction = (start_rate > 0.0f) ? 1.0f : -1.0f;
    const float span_remaining = direction * (request - start);
    const float span_brake = math::span(math::RateChange{std::fabs(start_rate), 0.0f}, -constraints.max_accel_);
    return span_remaining >= 0.0f && span_remaining < span_brake;
}

} // namespace

TargetDecision decide_target(float start, float request,
                             const RateTrapezoidConstrains &constraints,
                             float start_rate, BrakingPolicy policy) {
    if (policy == BrakingPolicy::bypass && insufficient_braking_span(start, request, constraints, start_rate)) {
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
        RateTrapezoidCore::plan(start, request, constraints, start_rate)
    };
}

} // namespace ctl::planning::trapezoid
