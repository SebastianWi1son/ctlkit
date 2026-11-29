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

    // Same order and error categories as check::validate_step, but each value is computed once:
    // the configuration was checked at construction, the weights are kept while dt stays the same,
    // and the step runs directly on the state. The state needs no check of its own: construction,
    // reset, set_state and solve only ever store finite values.
    [[nodiscard]] Result solve(float raw, float dt) {
        if (error_configuration_ != SignalError::none) { return failure(error_configuration_); }
        if (!std::isfinite(raw)) { return failure(SignalError::invalid_input); }
        if (!std::isfinite(dt) || dt <= 0.0f) { return failure(SignalError::invalid_dt); }
        if (dt != coefficient_dt_) {
            // An overflowing Tf + dt would give the finite weights 0 and 1; nothing later would see it.
            if (!std::isfinite(filter_.get_time_constant() + dt)) { return failure(SignalError::numerical_failure); }
            coefficients_ = detail::coefficients(filter_.get_time_constant(), dt);
            coefficient_dt_ = dt;
        }
        const float value = detail::step(coefficients_, raw, filter_.get_state());
        // No finite input is known to reach this, but a non-finite value must never be stored.
        if (!std::isfinite(value)) { return failure(SignalError::numerical_failure); }

        filter_.set_state(value);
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
    // The weights for coefficient_dt_; 0 marks them unprepared, since an accepted dt is positive.
    float coefficient_dt_ = 0.0f;
    detail::Coefficients coefficients_;
};

} // namespace ctl::signal::lpf
