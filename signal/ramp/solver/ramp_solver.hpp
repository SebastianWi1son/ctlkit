#pragma once

#include <cmath>

#include "common/numeric_predicates.hpp"
#include "signal/ramp/core/ramp.hpp"
#include "signal/ramp/solver/check/configuration.hpp"
#include "signal/ramp/solver/check/step.hpp"
#include "signal/ramp/solver/contracts/result.hpp"

#include <limits>

namespace ctl::signal::ramp {

class Solver {
public:
    explicit Solver(float rate_max)
        : ramp_(rate_max), error_configuration_(check::validate_configuration(rate_max)) {}

    [[nodiscard]] Result solve(float cmd, float dt) {
        if (error_configuration_ != SignalError::none) { return failure(error_configuration_); }
        const auto error = check::validate_step(ramp_.get_max_rate(), cmd, ramp_.get_state(), dt);
        if (error != SignalError::none) { return failure(error); }
        auto candidate = ramp_;
        const float value = candidate.calc(cmd, dt);
        if (!std::isfinite(value)) { return failure(SignalError::numerical_failure); }
        ramp_ = candidate;
        return { value, SignalError::none };
    }

    [[nodiscard]] SignalError set_state(float value) {
        if (error_configuration_ != SignalError::none) { return error_configuration_; }
        if (!std::isfinite(value)) { return SignalError::invalid_state; }
        ramp_.set_state(value);
        return SignalError::none;
    }

    void reset() { ramp_.reset(); }

    [[nodiscard]] float get_state() const { return ramp_.get_state(); }
    [[nodiscard]] SignalError configuration_error() const { return error_configuration_; }

private:
    static Result failure(SignalError error) { return { std::numeric_limits<float>::quiet_NaN(), error }; }

    Ramp ramp_;
    SignalError error_configuration_;
};


} // namespace ctl::signal::ramp
