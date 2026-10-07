"""Finite-domain errors and component-specific arithmetic/branch defects."""
from check_mutation_support import verify_suite

SOURCE = 'signal/src/solver/check/numerics.cpp'
MUTATIONS = [
    ('configuration rejection', SOURCE, 'error_config != SignalError::none) { return error_config; }\n    const auto error_input', 'error_config == SignalError::none) { return error_config; }\n    const auto error_input'),
    ('input rejection', SOURCE, 'error_input != SignalError::none', 'error_input == SignalError::none'),
    ('state rejection', SOURCE, 'error_state != SignalError::none', 'error_state == SignalError::none'),
    ('lpf denominator finite', SOURCE, '!std::isfinite(time_denominator)', 'std::isnan(time_denominator)'),
    ('lpf denominator addition', SOURCE, 'time_constant + dt', 'time_constant - dt'),
    ('lpf state weight', SOURCE, '1.0f - weight_input', '1.0f + weight_input'),
    ('ramp step multiplication', SOURCE, 'rate_max * dt', 'rate_max / dt'),
    ('ramp upper addition', SOURCE, 'value_previous + span_step', 'value_previous - span_step'),
    ('ramp upper finite', SOURCE, '!std::isfinite(value_upper)', 'std::isnan(value_upper)'),
    ('ramp branch equality', SOURCE, 'value_command > value_upper', 'value_command >= value_upper'),
    ('ramp branch reversal', SOURCE, 'value_command > value_upper', 'value_command < value_upper'),
    ('ramp lower subtraction', SOURCE, 'value_previous - span_step', 'value_previous + span_step'),
    ('ramp lower finite', SOURCE, '!std::isfinite(value_lower)', 'std::isnan(value_lower)'),
    ('deadzone sign policy', SOURCE, 'const auto error_config = validate_configuration_finite(range);', 'const auto error_config = range < 0.0f ? SignalError::invalid_configuration : validate_configuration_finite(range);'),
    ('deadzone input category', SOURCE, 'return validate_input(value_error);', 'return validate_state(value_error);'),
]

if __name__ == '__main__':
    verify_suite('signal_numerics', ['signal/src/solver/check/input.cpp', SOURCE],
                 ['tests/signal_numerics_test.cpp'], ['signal/solver/check/numerics.hpp'],
                 MUTATIONS, [SOURCE], 'Signal checks require finite-value checks')
