#pragma once

#include "pid/core/contracts/step.hpp"
#include "pid/solver/contracts/input.hpp"
#include "pid/solver/contracts/error.hpp"
#include "common/numeric_predicates.hpp"

#include <cmath>

namespace ctl::pid::check {

[[nodiscard]] inline StepInput snapshot_input(float command, float measure, float dt,
                                             const Ports *ports) {
    StepInput input;
    input.command_ = command;
    input.measure_ = measure;
    input.dt_ = dt;

    if (ports != nullptr) {
        input.has_meas_dot_ = ports->meas_dot_ != nullptr;
        if (input.has_meas_dot_) { input.meas_dot_ = *ports->meas_dot_; }
        input.limit_pos_ = ports->limit_pos_;
        input.limit_neg_ = ports->limit_neg_;
        input.feedforward_ = ports->feedforward_;
        input.tracking_ = ports->tracking_;
        if (input.tracking_) { input.tracking_output_ = ports->tracking_output_; }
    }

    return input;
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
