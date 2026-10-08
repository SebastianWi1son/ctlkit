#pragma once

#include <cmath>

#include "common/numeric_predicates.hpp"
#include "signal/shared/error.hpp"

namespace ctl::signal::lpf::check {


[[nodiscard]] inline SignalError validate_configuration(float time_constant) {
    return (std::isfinite(time_constant) && time_constant >= 0.0f)
        ? SignalError::none
        : SignalError::invalid_configuration;
}


} // namespace ctl::signal::lpf::check
