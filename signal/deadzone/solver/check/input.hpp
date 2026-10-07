#pragma once

#include "signal/shared/error.hpp"

namespace ctl::signal::check {

// Finite negative/zero range is valid; both modes share this request check.
[[nodiscard]] SignalError validate_deadzone_request(float range, float value_error);

} // namespace ctl::signal::check
