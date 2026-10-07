#include "phase_reference.hpp"
#include "planning/models/trapezoid/planner/math/math.hpp"

namespace ctl::planning::trapezoid::detail {

// elapsed is measured from this phase's start.
ReferenceState evaluate_phase_reference(const Phase &phase, float elapsed) {
    const auto &start = phase.phase_start_;
    return {
        start.value_ + math::span(start.rate_, start.accel_, elapsed),
        math::rate_at(start.rate_, start.accel_, elapsed),
        start.accel_
    };
}

} // namespace ctl::planning::trapezoid::detail
