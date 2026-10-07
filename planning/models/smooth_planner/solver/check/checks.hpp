#pragma once

#include "planning/models/smooth_planner/solver/contracts/stage_values.hpp"
#include "signal/solver/contracts/error.hpp"

namespace ctl::planning::smooth::check {

[[nodiscard]] ctl::signal::SignalError validate_configuration_finite(float rate_max,
    float time_constant);
[[nodiscard]] ctl::signal::SignalError validate_state(const StageValues &state);
[[nodiscard]] ctl::signal::SignalError validate_candidate(const StageValues &candidate);

// Requires nonnegative configuration signs. Candidate values must be supplied
// by the caller's calculation; this checks representation, not their provenance.
[[nodiscard]] ctl::signal::SignalError validate_step_numerics(float rate_max,
    float time_constant, float value_command, float dt,
    const StageValues &state_previous, const StageValues &state_candidate);

} // namespace ctl::planning::smooth::check
