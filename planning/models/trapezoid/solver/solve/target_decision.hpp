#pragma once

#include "planning/models/trapezoid/planner/contracts/constraints.hpp"
#include "../contracts/policy.hpp"
#include "../contracts/result.hpp"

namespace ctl::planning::trapezoid {

// Requires valid core inputs and a declared policy value.
[[nodiscard]] TargetDecision decide_target(float start, float request,
                                           const RateTrapezoidConstrains &constraints,
                                           float start_rate, BrakingPolicy policy);

} // namespace ctl::planning::trapezoid
