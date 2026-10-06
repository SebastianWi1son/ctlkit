#pragma once

#include "planning/trapezoid/core/trapezoid_core.hpp"

namespace ctl::planning::trapezoid::detail {

struct PhaseTiming {
    float accel_time_;
    float cruise_time_;
    float brake_time_;
};

float calculate_direction(float span_target, float start_rate, const RateTrapezoidConstrains &constrains);
PhaseTiming calculate_phase_timing(float span_directed, float start_rate, const RateTrapezoidConstrains &constrains);
ReferenceState evaluate_phase_reference(const Phase &phase, float elapsed);
RateTrapezoidProfile construct_profile(float target, const ReferenceState &first_phase_start, const PhaseTiming &timing);

} // namespace ctl::planning::trapezoid::detail
