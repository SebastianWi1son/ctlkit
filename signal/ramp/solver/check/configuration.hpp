#pragma once

#include <cmath>

#include "common/numeric_predicates.hpp"
#include "signal/shared/error.hpp"

namespace ctl::signal::ramp::check {


[[nodiscard]] inline SignalError validate_configuration(float rate_max) {
    return (std::isfinite(rate_max) && rate_max >= 0.0f)
        ? SignalError::none
        : SignalError::invalid_configuration;
}


} // namespace ctl::signal::ramp::check
