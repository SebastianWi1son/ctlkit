#pragma once

#include "pid/core/contracts/step.hpp"
#include "pid/solver/contracts/input.hpp"
#include "pid/solver/contracts/error.hpp"
#include "common/numeric_predicates.hpp"

#include <cmath>

namespace ctl::pid::check {

[[nodiscard]] inline StepInput snapshot_input(float command, float measure, float dt,
                                             const Ports *ports) {
    // Every field is written exactly once: zero-filling first and overwriting makes size-optimised
    // builds call memset on every tick.
    if (ports == nullptr) {
        return {command, measure, dt, 0.0f, false, false, false, 0.0f, false, 0.0f};
    }
    const bool has_meas_dot = ports->meas_dot_ != nullptr;
    return {
        command, measure, dt, has_meas_dot ? *ports->meas_dot_ : 0.0f, has_meas_dot,
        ports->limit_pos_, ports->limit_neg_, ports->feedforward_, ports->tracking_,
        ports->tracking_ ? ports->tracking_output_ : 0.0f
    };
}

[[nodiscard]] inline Error validate_input(const StepInput &input) {
    if (!std::isfinite(input.command_) || !std::isfinite(input.measure_)) { return Error::invalid_input; }
    if (!std::isfinite(input.dt_)) { return Error::invalid_dt; }
    if (input.has_meas_dot_ && !std::isfinite(input.meas_dot_)) { return Error::invalid_input; }
    if (!std::isfinite(input.feedforward_)) { return Error::invalid_input; }
    if (input.tracking_ && !std::isfinite(input.tracking_output_)) { return Error::invalid_input; }
    return Error::none;
}

}
