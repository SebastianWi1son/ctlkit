#pragma once

#include "signal/solver/contracts/error.hpp"

namespace ctl::signal::check {

// Configuration signs are caller prerequisites: time_constant >= 0, rate_max >= 0.
// These checks validate finite input/state/config and positive finite dt themselves.
[[nodiscard]] SignalError validate_lpf_numerics(float time_constant, float value_raw,
    float value_previous, float dt);
[[nodiscard]] SignalError validate_ramp_numerics(float rate_max, float value_command,
    float value_previous, float dt);

// Finite range may be negative or zero; valid for either soft/hard mode.
[[nodiscard]] SignalError validate_deadzone_request(float range, float value_error);

} // namespace ctl::signal::check
