#pragma once

#include "signal/lpf/solver/check/configuration.hpp"
#include "signal/ramp/solver/check/configuration.hpp"

namespace ctl::planning::smooth_planner::check {

using SignalError = ctl::signal::SignalError;

[[nodiscard]] inline SignalError validate_configuration(float rate_max, float time_constant) {
    const auto error_rate = signal::ramp::check::validate_configuration(rate_max);
    if (error_rate != SignalError::none) { return error_rate; }
    return signal::lpf::check::validate_configuration(time_constant);
}

} // namespace ctl::planning::smooth_planner::check
