#pragma once

#include "signal/deadzone/core/deadzone.hpp"
#include "signal/deadzone/solver/check/configuration.hpp"
#include "signal/deadzone/solver/check/step.hpp"
#include "signal/deadzone/solver/contracts/result.hpp"

#include <cmath>
#include <limits>

namespace ctl::signal::deadzone {

class Solver {
public:
    explicit Solver(float range = 0.0f, bool soft = true)
        : deadzone_(range, soft), error_configuration_(check::validate_configuration(range)) {}

    [[nodiscard]] Result solve(float value_error) const {
        if (error_configuration_ != SignalError::none) { return failure(error_configuration_); }
        const auto error = check::validate_step(deadzone_.get_range(), value_error);
        if (error != SignalError::none) { return failure(error); }
        const float value = deadzone_.calc(value_error);
        if (!std::isfinite(value)) { return failure(SignalError::numerical_failure); }
        return {value, SignalError::none};
    }

    [[nodiscard]] SignalError configuration_error() const { return error_configuration_; }

private:
    static Result failure(SignalError error) { return {std::numeric_limits<float>::quiet_NaN(), error}; }

    Deadzone deadzone_;
    SignalError error_configuration_;
};

} // namespace ctl::signal::deadzone
