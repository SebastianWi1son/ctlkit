#pragma once

#include "planning/models/trapezoid/planner/contracts/profile.hpp"
#include "planning/models/trapezoid/solver/contracts/error.hpp"

namespace ctl::planning::trapezoid::check {

// Checks finite reference fields and nonnegative finite elapsed itself.
// elapsed is relative to this phase; duration_ is not used by the formula.
[[nodiscard]] SolverError validate_phase_evaluation_numerics(const Phase &phase,
    float elapsed);

// Requires validate_profile_structure == none; elapsed is relative to the profile.
[[nodiscard]] SolverError validate_profile_evaluation_numerics(const RateTrapezoidProfile &profile,
    float elapsed);

} // namespace ctl::planning::trapezoid::check
