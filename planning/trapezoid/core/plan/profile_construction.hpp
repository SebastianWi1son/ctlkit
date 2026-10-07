#pragma once

#include "../contracts/constraints.hpp"
#include "../contracts/profile.hpp"

namespace ctl::planning::trapezoid::detail {

struct PhaseTiming {
    float accel_time_;
    float cruise_time_;
    float brake_time_;
};

struct PlanSolution {
    float direction_;
    PhaseTiming timing_;
    bool numerics_valid_;
};

// Compensated stop-point residual. Unrepresentable arithmetic returns NaN.
[[nodiscard]] float calculate_stop_residual(float value_start, float value_target,
    float rate_initial, float accel_max);

// Shared by the Planner and its numerical checks; no Solver dependency.
[[nodiscard]] PlanSolution calculate_plan(float value_start, float value_target,
    float rate_initial, const RateTrapezoidConstrains &constraints);
RateTrapezoidProfile construct_profile(float target, const ReferenceState &first_phase_start, const PhaseTiming &timing);

} // namespace ctl::planning::trapezoid::detail
