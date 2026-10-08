#pragma once

#include "planning/smooth_planner/core/contracts/state.hpp"
#include "planning/smooth_planner/solver/check/configuration.hpp"
#include "signal/lpf/core/lpf.hpp"
#include "signal/lpf/solver/check/step.hpp"
#include "signal/ramp/core/ramp.hpp"
#include "signal/ramp/solver/check/step.hpp"

#include <cmath>

namespace ctl::planning::smooth_planner::check {

namespace detail {

[[nodiscard]] inline SignalError validate_state(const State &state) {
    return std::isfinite(state.ramp_) && std::isfinite(state.filter_first_)
        && std::isfinite(state.filter_second_)
        ? SignalError::none : SignalError::invalid_state;
}

} // namespace detail

// Complete preflight from one snapshot. Derive stage inputs with the actual
// primitives, so callers do not have to supply hypothetical candidate values.
[[nodiscard]] inline SignalError validate_step(float rate_max, float time_constant,
                                              float value_command, float dt,
                                              const State &state_previous) {
    const auto error_configuration = validate_configuration(rate_max, time_constant);
    if (error_configuration != SignalError::none) { return error_configuration; }
    if (!std::isfinite(value_command)) { return SignalError::invalid_input; }
    const auto error_state = detail::validate_state(state_previous);
    if (error_state != SignalError::none) { return error_state; }
    if (!std::isfinite(dt) || dt <= 0.0f) { return SignalError::invalid_dt; }

    const auto error_ramp = signal::ramp::check::validate_step(rate_max, value_command,
                                                            state_previous.ramp_, dt);
    if (error_ramp != SignalError::none) { return error_ramp; }
    signal::ramp::Ramp ramp_candidate(rate_max);
    ramp_candidate.set_state(state_previous.ramp_);
    const float value_ramp = ramp_candidate.calc(value_command, dt);
    if (!std::isfinite(value_ramp)) { return SignalError::numerical_failure; }

    const auto error_first = signal::lpf::check::validate_step(time_constant, value_ramp,
                                                             state_previous.filter_first_, dt);
    if (error_first != SignalError::none) { return error_first; }
    signal::lpf::LPF filter_candidate(time_constant);
    filter_candidate.set_state(state_previous.filter_first_);
    const float value_first = filter_candidate.calc(value_ramp, dt);
    if (!std::isfinite(value_first)) { return SignalError::numerical_failure; }

    return signal::lpf::check::validate_step(time_constant, value_first,
                                            state_previous.filter_second_, dt);
}

} // namespace ctl::planning::smooth_planner::check
