#pragma once

#include "planning/models/trapezoid/planner/contracts/constraints.hpp"

namespace ctl::planning::trapezoid::check {

bool insufficient_braking_span(float start, float request,
                               const RateTrapezoidConstrains &constraints, float start_rate);

} // namespace ctl::planning::trapezoid::check
