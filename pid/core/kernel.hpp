#pragma once

#include "pid/core/contracts/step.hpp"

namespace ctl::pid::detail {

// Internal, not part of the public contract.

// The feature set a kernel instance is compiled for. Every switch is true here, which is the one
// set PID and Core use. A disabled feature removes its branches and arithmetic at compile time
// (see core/kernel_impl.hpp); which sets exist is decided by the library, not by callers.
struct FullFeatures {
    static constexpr bool derivative = true;               // kd, Tf and the external derivative port.
    static constexpr bool integral = true;                 // ki, the integral state and tracking.
    static constexpr bool integral_limit = true;           // i_range.
    static constexpr bool integral_separation = true;      // thresh_i_sep and its hysteresis.
    static constexpr bool conditional_integration = true;  // The switch and the downstream limit flags.
    static constexpr bool back_calculation = true;         // Tt.
    static constexpr bool output_limit = true;             // out_range.
    static constexpr bool feedforward = true;              // The feedforward port.
};

// Every switch that depends on the integral must be off when the integral is.
template <class Features>
struct FeatureRules {
    static_assert(Features::integral || !Features::integral_limit, "integral_limit requires integral");
    static_assert(Features::integral || !Features::integral_separation, "integral_separation requires integral");
    static_assert(Features::integral || !Features::conditional_integration,
                  "conditional_integration requires integral");
    static_assert(Features::integral || !Features::back_calculation, "back_calculation requires integral");
    static constexpr bool valid = true;
};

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

// Defined in core/kernel_impl.hpp, which only the library's own translation units include: every
// instance is compiled under the library's floating-point policy, never under a caller's options.

// Requires a checked configuration and a resolved positive dt. Every factor keeps the operand
// order the step used before caching, so cached and fresh factors give the same bits. Factors of
// disabled features stay zero. Returned by value so a caller's local needs no zero-fill first.
template <class Features>
[[nodiscard]] Coefficients prepare(const Config &configuration, float dt);

// The single PID step behind Core::calc, Core::calc_with_diagnostics and PID. Same
// preconditions as Core::calc, plus coefficients prepared for this configuration and input.dt_.
//
// On success writes history_next, observation and the status flags in place and returns
// CoreError::none, so a caller can pass its own persistent members instead of copying a
// Candidate. history_next and observation are written only after every check has passed,
// and every read of previous happens before that, so history_next may be the same object
// as previous. On failure nothing but diagnostics is written; callers that deliver
// diagnostics must clear them.
template <class Features>
[[nodiscard]] CoreError step(const Config &configuration, const Coefficients &coefficients,
                             const History &previous, const StepInput &input,
                             History &history_next, State &observation, StepStatus &status,
                             Diagnostics *diagnostics);

}
