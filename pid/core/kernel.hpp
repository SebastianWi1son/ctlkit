#pragma once

#include "pid/core/contracts/step.hpp"

namespace ctl::pid::detail {

// Internal, not part of the public contract.

// The dt-dependent factors of one step. They depend only on the configuration and dt, so a
// controller may keep them while both stay the same. dt_ == 0 marks them unprepared: a
// resolved PID period is always positive.
struct Coefficients {
    float dt_ = 0.0f;
    float integral_ = 0.0f;          // ki * dt * 0.5, multiplied by the error sum.
    float derivative_ = 0.0f;        // -kd * (1 / dt), multiplied by the measurement difference.
    float filter_alpha_ = 0.0f;      // dt / (Tf + dt), as in signal::lpf::LPF::calc.
    float filter_keep_ = 0.0f;       // 1 - filter_alpha_.
    float back_calculation_ = 0.0f;  // dt / (Tt + dt); only computed when Tt > 0.
};

// Requires a checked configuration and a resolved positive dt. Every factor keeps the operand
// order the step used before caching, so cached and fresh factors give the same bits.
void prepare(Coefficients &coefficients, const Config &configuration, float dt);

// The single PID step behind Core::calc, Core::calc_with_diagnostics and PID. Same
// preconditions as Core::calc, plus coefficients prepared for this configuration and input.dt_.
//
// On success writes history_next, observation and the status flags in place and returns
// CoreError::none, so a caller can pass its own persistent members instead of copying a
// Candidate. history_next and observation are written only after every check has passed,
// and every read of previous happens before that, so history_next may be the same object
// as previous. On failure nothing but diagnostics is written; callers that deliver
// diagnostics must clear them.
[[nodiscard]] CoreError step(const Config &configuration, const Coefficients &coefficients,
                             const History &previous, const StepInput &input,
                             History &history_next, State &observation, StepStatus &status,
                             Diagnostics *diagnostics);

}
