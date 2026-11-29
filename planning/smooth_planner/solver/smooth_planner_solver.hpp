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

    // Same order and error categories as check::validate_step, but each stage is computed once:
    // the configuration was checked at construction, the Ramp span and the filter weights (one set,
    // as both filters share Tf) are kept while dt stays the same, and the stages run directly on
    // the snapshot. The state needs no check of its own: construction, reset, set_state and solve
    // only ever store finite values.
    [[nodiscard]] Result solve(float cmd, float dt) {
        using signal::SignalError;
        if (error_configuration_ != SignalError::none) { return failure(error_configuration_); }
        if (!std::isfinite(cmd)) { return failure(SignalError::invalid_input); }
        if (!std::isfinite(dt) || dt <= 0.0f) { return failure(SignalError::invalid_dt); }
        if (dt != coefficient_dt_) {
            // An overflowing Tf + dt would give the finite weights 0 and 1; nothing later would see
            // it. An overflowing span needs no check here: it makes the upper bound below infinite.
            if (!std::isfinite(planner_.get_time_constant() + dt)) { return failure(SignalError::numerical_failure); }
            span_ = planner_.get_max_rate() * dt;
            coefficients_ = signal::lpf::detail::coefficients(planner_.get_time_constant(), dt);
            coefficient_dt_ = dt;
        }

        const State previous = planner_.get_state();
        // Ramp::calc with the kept span. It passes an overflowed bound through silently, so each
        // bound it compares against is checked first, with the same short circuit.
        const float upper = previous.ramp_ + span_;
        if (!std::isfinite(upper)) { return failure(SignalError::numerical_failure); }
        float value_ramp = cmd;
        if (cmd > upper) {
            value_ramp = upper;
        } else {
            const float lower = previous.ramp_ - span_;
            if (!std::isfinite(lower)) { return failure(SignalError::numerical_failure); }
            if (cmd < lower) { value_ramp = lower; }
        }
        const float value_first = signal::lpf::detail::step(coefficients_, value_ramp, previous.filter_first_);
        const float value_second = signal::lpf::detail::step(coefficients_, value_first, previous.filter_second_);
        // A non-finite first stage stays non-finite in the second (alpha > 0, or alpha == 0 and
        // 0 * inf is NaN), so one check covers both. No finite input is known to reach it, but a
        // non-finite value must never be stored.
        if (!std::isfinite(value_second)) { return failure(SignalError::numerical_failure); }

        planner_.set_state(State{value_ramp, value_first, value_second});
        return {value_second, SignalError::none};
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
    // The Ramp span and filter weights for coefficient_dt_; 0 marks them unprepared, since an
    // accepted dt is positive.
    float coefficient_dt_ = 0.0f;
    float span_ = 0.0f;
    signal::lpf::detail::Coefficients coefficients_;
};

} // namespace ctl::planning::smooth_planner
