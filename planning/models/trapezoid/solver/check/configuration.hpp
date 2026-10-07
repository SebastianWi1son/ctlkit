#pragma once

#include "planning/models/trapezoid/planner/contracts/constraints.hpp"
#include "planning/models/trapezoid/solver/contracts/error.hpp"

namespace ctl::planning::trapezoid::check {

[[nodiscard]] SolverError validate_constraints(const RateTrapezoidConstrains &constraints);

} // namespace ctl::planning::trapezoid::check
