#pragma once

#include "common/numeric_predicates.hpp"
#include "signal/shared/error.hpp"

#include <cmath>

namespace ctl::signal::deadzone::check {

// Finite negative/zero range preserves the primitive's identity semantics.
[[nodiscard]] inline SignalError validate_configuration(float range) {
    return std::isfinite(range) ? SignalError::none : SignalError::invalid_configuration;
}

} // namespace ctl::signal::deadzone::check
