#pragma once

#include "planning/trapezoid/planner/contracts/profile.hpp"
#include "planning/trapezoid/solver/contracts/error.hpp"

namespace ctl::planning::trapezoid::check {

// Checks stored fields and durations, not trajectory continuity.
[[nodiscard]] SolverError validate_profile_structure(
    const RateTrapezoidProfile &profile);

} // namespace ctl::planning::trapezoid::check
