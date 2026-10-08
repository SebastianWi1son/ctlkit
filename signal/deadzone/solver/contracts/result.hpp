#pragma once

#include "signal/shared/error.hpp"

#include <limits>

namespace ctl::signal::deadzone {

struct Result {
    float value_ = std::numeric_limits<float>::quiet_NaN();
    SignalError error_ = SignalError::numerical_failure;
};

} // namespace ctl::signal::deadzone
