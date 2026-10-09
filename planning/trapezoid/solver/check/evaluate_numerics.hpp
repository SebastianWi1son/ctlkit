#pragma once

#include "planning/trapezoid/core/contracts/profile.hpp"
#include "planning/trapezoid/solver/contracts/error.hpp"

namespace ctl::planning::trapezoid::check {

// Optional output receives the checked reference only on success.
// Checks finite reference fields and nonnegative finite elapsed itself.
// elapsed is relative to this phase; duration_ is not used by the formula.
[[nodiscard]] SolverError validate_phase_evaluation_numerics(const Phase &phase,
    float elapsed, ReferenceState *output = nullptr);

// Requires validate_profile_structure == none; elapsed is relative to the profile.
[[nodiscard]] SolverError validate_profile_evaluation_numerics(const RateTrapezoidProfile &profile,
    float elapsed, ReferenceState *output = nullptr);

} // namespace ctl::planning::trapezoid::check
