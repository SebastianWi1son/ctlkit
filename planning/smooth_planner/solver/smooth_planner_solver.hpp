#pragma once

#include "planning/smooth_planner/core/smooth_planner.hpp"
#include "planning/smooth_planner/solver/check/configuration.hpp"
#include "planning/smooth_planner/solver/check/step.hpp"
#include "planning/smooth_planner/solver/contracts/result.hpp"

#include <cmath>
#include <limits>

namespace ctl::planning::smooth_planner {

class Solver {
public:
    explicit Solver(float rate_max, float time_constant)
        : planner_(rate_max, time_constant),
          error_configuration_(check::validate_configuration(rate_max, time_constant)) {}

    [[nodiscard]] Result solve(float cmd, float dt) {
        if (error_configuration_ != signal::SignalError::none) { return failure(error_configuration_); }
        const auto error = check::validate_step(planner_.get_max_rate(), planner_.get_time_constant(),
                                                cmd, dt, planner_.get_state());
        if (error != signal::SignalError::none) { return failure(error); }

        auto candidate = planner_;
        const float value = candidate.calc(cmd, dt);
        if (!std::isfinite(value)
            || check::detail::validate_state(candidate.get_state()) != signal::SignalError::none) { return failure(signal::SignalError::numerical_failure); }

        planner_ = candidate;
        return {value, signal::SignalError::none};
    }

    [[nodiscard]] signal::SignalError set_state(float value) {
        return set_state(State{value, value, value});
    }

    [[nodiscard]] signal::SignalError set_state(const State &state) {
        if (error_configuration_ != signal::SignalError::none) { return error_configuration_; }
        const auto error = check::detail::validate_state(state);
        if (error != signal::SignalError::none) { return error; }
        planner_.set_state(state);
        return signal::SignalError::none;
    }

    void reset() { planner_.reset(); }

    [[nodiscard]] State get_state() const { return planner_.get_state(); }
    [[nodiscard]] signal::SignalError configuration_error() const { return error_configuration_; }

private:
    static Result failure(signal::SignalError error) {
        return {std::numeric_limits<float>::quiet_NaN(), error};
    }

    SmoothPlanner planner_;
    signal::SignalError error_configuration_;
};

} // namespace ctl::planning::smooth_planner
