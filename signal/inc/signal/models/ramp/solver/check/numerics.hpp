#pragma once

#include "signal/shared/error.hpp"

namespace ctl::signal::check {

// Requires nonnegative configuration sign; validates finite inputs/state and positive dt.
[[nodiscard]] SignalError validate_ramp_numerics(float rate_max, float value_command,
    float value_previous, float dt);

} // namespace ctl::signal::check
