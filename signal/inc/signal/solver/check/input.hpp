#pragma once

#include "signal/solver/contracts/error.hpp"

namespace ctl::signal::check {

// Checks finite representation only; component-specific sign policy is separate.
[[nodiscard]] SignalError validate_configuration_finite(float value_config);
[[nodiscard]] SignalError validate_input(float value_input);
[[nodiscard]] SignalError validate_state(float value_state);
[[nodiscard]] SignalError validate_dt(float dt);
[[nodiscard]] SignalError validate_output(float value_output);

} // namespace ctl::signal::check
