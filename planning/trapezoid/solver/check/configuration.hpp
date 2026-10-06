#pragma once

#include "planning/trapezoid/planner/contracts/constraints.hpp"
#include "planning/trapezoid/solver/contracts/error.hpp"

namespace ctl::planning::trapezoid::check {

[[nodiscard]] SolverError validate_constraints(const RateTrapezoidConstrains &constraints);

} // namespace ctl::planning::trapezoid::check
