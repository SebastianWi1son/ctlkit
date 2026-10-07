#pragma once

#include "planning/models/trapezoid/planner/contracts/reference_state.hpp"
#include "planning/models/trapezoid/solver/contracts/error.hpp"

namespace ctl::planning::trapezoid::check {

[[nodiscard]] SolverError validate_elapsed(float elapsed);

[[nodiscard]] SolverError validate_reference(const ReferenceState &reference);

} // namespace ctl::planning::trapezoid::check
