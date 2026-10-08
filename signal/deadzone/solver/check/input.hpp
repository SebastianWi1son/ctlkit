#pragma once

#include "signal/deadzone/solver/check/step.hpp"

namespace ctl::signal::deadzone::check {

// Preserve the existing request interface; the complete check lives in step.

[[nodiscard]] inline SignalError validate_request(float range, float value_error) {
    return validate_step(range, value_error);
}

} // namespace ctl::signal::deadzone::check
