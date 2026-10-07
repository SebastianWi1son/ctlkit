#pragma once

#include "signal/shared/error.hpp"

namespace ctl::signal::check {

// Requires nonnegative configuration sign; validates finite inputs/state and positive dt.
[[nodiscard]] SignalError validate_lpf_numerics(float time_constant, float value_raw,
    float value_previous, float dt);

} // namespace ctl::signal::check
