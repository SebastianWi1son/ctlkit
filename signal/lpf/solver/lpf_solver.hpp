#pragma once

#include <cmath>

#include "common/numeric_predicates.hpp"
#include "signal/lpf/core/lpf.hpp"
#include "signal/lpf/solver/check/configuration.hpp"
#include "signal/lpf/solver/check/step.hpp"
#include "signal/lpf/solver/contracts/result.hpp"

#include <limits>

namespace ctl::signal::lpf {

class Solver {
public:
    explicit Solver(float time_constant)
        : filter_(time_constant),
          error_configuration_(check::validate_configuration(time_constant)) {}

    [[nodiscard]] Result solve(float raw, float dt) {
        if (error_configuration_ != SignalError::none) { return failure(error_configuration_); }

        const auto error = check::validate_step(filter_.get_time_constant(), raw,
                                                    filter_.get_state(), dt);
        if (error != SignalError::none) { return failure(error); }

        auto candidate = filter_;
        const float value = candidate.calc(raw, dt);
        if (!std::isfinite(value)) { return failure(SignalError::numerical_failure); }

        filter_ = candidate;
        return {value, SignalError::none};
    }

    [[nodiscard]] SignalError set_state(float value) {
        if (error_configuration_ != SignalError::none) { return error_configuration_; }
        if (!std::isfinite(value)) { return SignalError::invalid_state; }

        filter_.set_state(value);
        return SignalError::none;
    }

    void reset() { filter_.reset(); }

    [[nodiscard]] float get_state() const { return filter_.get_state(); }

    [[nodiscard]] SignalError configuration_error() const { return error_configuration_; }

private:
    static Result failure(SignalError error) { return {std::numeric_limits<float>::quiet_NaN(), error}; }

    LPF filter_;
    SignalError error_configuration_;
};

} // namespace ctl::signal::lpf
