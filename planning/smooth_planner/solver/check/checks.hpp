#pragma once

#include "planning/smooth_planner/solver/contracts/stage_values.hpp"
#include "signal/shared/error.hpp"

#include "planning/shared/numeric_predicates.hpp"
#include "signal/lpf/solver/check/numerics.hpp"
#include "signal/ramp/solver/check/numerics.hpp"

namespace ctl::planning::smooth_planner::check {

// Requires nonnegative configuration signs. Candidate values must be supplied
// by the caller's calculation; this checks representation, not their provenance.

using SignalError = ctl::signal::SignalError;

[[nodiscard]] inline SignalError validate_configuration_finite(float rate_max, float time_constant) {
    const auto error_rate = predicates::is_finite(rate_max) ? SignalError::none : SignalError::invalid_configuration;
    if (error_rate != SignalError::none) { return error_rate; }
    return predicates::is_finite(time_constant) ? SignalError::none : SignalError::invalid_configuration;
}

[[nodiscard]] inline SignalError validate_state(const StageValues &state) {
    const auto error_ramp = predicates::is_finite(state.ramp_) ? SignalError::none : SignalError::invalid_state;
    if (error_ramp != SignalError::none) { return error_ramp; }
    const auto error_first = predicates::is_finite(state.filter_first_) ? SignalError::none : SignalError::invalid_state;
    if (error_first != SignalError::none) { return error_first; }
    return predicates::is_finite(state.filter_second_) ? SignalError::none : SignalError::invalid_state;
}

[[nodiscard]] inline SignalError validate_candidate(const StageValues &candidate) {
    const auto error_ramp = predicates::is_finite(candidate.ramp_) ? SignalError::none : SignalError::numerical_failure;
    if (error_ramp != SignalError::none) { return error_ramp; }
    const auto error_first = predicates::is_finite(candidate.filter_first_) ? SignalError::none : SignalError::numerical_failure;
    if (error_first != SignalError::none) { return error_first; }
    return predicates::is_finite(candidate.filter_second_) ? SignalError::none : SignalError::numerical_failure;
}

[[nodiscard]] inline SignalError validate_step_numerics(float rate_max, float time_constant,
    float value_command, float dt, const StageValues &state_previous,
    const StageValues &state_candidate) {
    const auto error_config = validate_configuration_finite(rate_max, time_constant);
    if (error_config != SignalError::none) { return error_config; }
    const auto error_input = predicates::is_finite(value_command) ? SignalError::none : SignalError::invalid_input;
    if (error_input != SignalError::none) { return error_input; }
    const auto error_state = validate_state(state_previous);
    if (error_state != SignalError::none) { return error_state; }
    const auto error_dt = predicates::is_finite(dt) && dt > 0.0f ? SignalError::none : SignalError::invalid_dt;
    if (error_dt != SignalError::none) { return error_dt; }
    const auto error_candidate = validate_candidate(state_candidate);
    if (error_candidate != SignalError::none) { return error_candidate; }

    const auto error_ramp = ctl::signal::ramp::check::validate_numerics(rate_max, value_command,
        state_previous.ramp_, dt);
    if (error_ramp != SignalError::none) { return error_ramp; }
    const auto error_first = ctl::signal::lpf::check::validate_numerics(time_constant, state_candidate.ramp_,
        state_previous.filter_first_, dt);
    if (error_first != SignalError::none) { return error_first; }
    return ctl::signal::lpf::check::validate_numerics(time_constant, state_candidate.filter_first_,
        state_previous.filter_second_, dt);
}

} // namespace ctl::planning::smooth_planner::check
