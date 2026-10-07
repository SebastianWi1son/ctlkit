#pragma once

namespace ctl::signal {

enum class SignalError {
    none,
    invalid_configuration,
    invalid_input,
    invalid_state,
    invalid_dt,
    numerical_failure
};

} // namespace ctl::signal
