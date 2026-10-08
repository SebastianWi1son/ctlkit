#pragma once

#include "signal/shared/error.hpp"

#include <limits>

namespace ctl::planning::smooth_planner {

struct Result {
    float value_ = std::numeric_limits<float>::quiet_NaN();
    ctl::signal::SignalError error_ = ctl::signal::SignalError::numerical_failure;
};

} // namespace ctl::planning::smooth_planner
