#pragma once

#include "planning/models/trapezoid/planner/contracts/constraints.hpp"
#include "planning/models/trapezoid/solver/contracts/error.hpp"

namespace ctl::planning::trapezoid::check {

// Requires validated constraints, initial state and target.
[[nodiscard]] SolverError validate_plan_base_numerics(float start, float target,
    const RateTrapezoidConstrains &constraints,
    float rate_initial);

// Requires validated inputs and validate_plan_base_numerics == none.
[[nodiscard]] SolverError validate_plan_timing_numerics(float start, float target,
    const RateTrapezoidConstrains &constraints, float rate_initial);

} // namespace ctl::planning::trapezoid::check
