#include "checks.hpp"
#include "signal/solver/check/input.hpp"
#include "signal/solver/check/numerics.hpp"

namespace ctl::planning::smooth::check {

using SignalError = ctl::signal::SignalError;
namespace sc = ctl::signal::check;

SignalError validate_configuration_finite(float rate_max, float time_constant) {
    const auto error_rate = sc::validate_configuration_finite(rate_max);
    if (error_rate != SignalError::none) { return error_rate; }
    return sc::validate_configuration_finite(time_constant);
}

SignalError validate_state(const StageValues &state) {
    const auto error_ramp = sc::validate_state(state.ramp_);
    if (error_ramp != SignalError::none) { return error_ramp; }
    const auto error_first = sc::validate_state(state.filter_first_);
    if (error_first != SignalError::none) { return error_first; }
    return sc::validate_state(state.filter_second_);
}

SignalError validate_candidate(const StageValues &candidate) {
    const auto error_ramp = sc::validate_output(candidate.ramp_);
    if (error_ramp != SignalError::none) { return error_ramp; }
    const auto error_first = sc::validate_output(candidate.filter_first_);
    if (error_first != SignalError::none) { return error_first; }
    return sc::validate_output(candidate.filter_second_);
}

SignalError validate_step_numerics(float rate_max, float time_constant,
    float value_command, float dt, const StageValues &state_previous,
    const StageValues &state_candidate) {
    const auto error_config = validate_configuration_finite(rate_max, time_constant);
    if (error_config != SignalError::none) { return error_config; }
    const auto error_input = sc::validate_input(value_command);
    if (error_input != SignalError::none) { return error_input; }
    const auto error_state = validate_state(state_previous);
    if (error_state != SignalError::none) { return error_state; }
    const auto error_dt = sc::validate_dt(dt);
    if (error_dt != SignalError::none) { return error_dt; }
    const auto error_candidate = validate_candidate(state_candidate);
    if (error_candidate != SignalError::none) { return error_candidate; }

    const auto error_ramp = sc::validate_ramp_numerics(rate_max, value_command,
        state_previous.ramp_, dt);
    if (error_ramp != SignalError::none) { return error_ramp; }
    const auto error_first = sc::validate_lpf_numerics(time_constant, state_candidate.ramp_,
        state_previous.filter_first_, dt);
    if (error_first != SignalError::none) { return error_first; }
    return sc::validate_lpf_numerics(time_constant, state_candidate.filter_first_,
        state_previous.filter_second_, dt);
}

} // namespace ctl::planning::smooth::check
