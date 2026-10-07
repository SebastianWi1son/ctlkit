#pragma once

#include "planning/models/trapezoid/planner/contracts/constraints.hpp"
#include "planning/models/trapezoid/solver/contracts/error.hpp"

namespace ctl::planning::trapezoid::check {

// Requires constraints that passed validate_constraints().
[[nodiscard]] SolverError validate_initial_state(float value, float rate, const RateTrapezoidConstrains &constraints);
[[nodiscard]] SolverError validate_target(float target);
[[nodiscard]] SolverError validate_dt(float dt);

} // namespace ctl::planning::trapezoid::check
