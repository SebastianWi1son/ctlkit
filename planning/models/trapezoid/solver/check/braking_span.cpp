#include "braking_span.hpp"
#include "planning/models/trapezoid/planner/math/math.hpp"

#include <cmath>

namespace ctl::planning::trapezoid::check {

bool insufficient_braking_span(float start, float request,
                               const RateTrapezoidConstrains &constraints, float start_rate) {
    if (start_rate == 0.0f) { return false; }

    const float direction = (start_rate > 0.0f) ? 1.0f : -1.0f;
    const float span_remaining = direction * (request - start);
    const float span_brake = math::span(math::RateChange{std::fabs(start_rate), 0.0f}, -constraints.max_accel_);
    return span_remaining >= 0.0f && span_remaining < span_brake;
}

} // namespace ctl::planning::trapezoid::check
