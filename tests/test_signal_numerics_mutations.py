"""Finite-domain errors and component-specific arithmetic/branch defects."""
from check_mutation_support import verify_suite

SOURCE = 'signal/src/models/lpf/solver/check/numerics.cpp'
RAMP = 'signal/src/models/ramp/solver/check/numerics.cpp'
DEADZONE = 'signal/src/models/deadzone/solver/check/input.cpp'
MUTATIONS = [
    ('configuration rejection', SOURCE, 'error_config != SignalError::none) { return error_config; }\n    const auto error_input', 'error_config == SignalError::none) { return error_config; }\n    const auto error_input'),
    ('input rejection', SOURCE, 'error_input != SignalError::none', 'error_input == SignalError::none'),
    ('state rejection', SOURCE, 'error_state != SignalError::none', 'error_state == SignalError::none'),
    ('lpf denominator finite', SOURCE, '!predicates::is_finite(time_denominator)', 'std::isnan(time_denominator)'),
    ('lpf denominator addition', SOURCE, 'time_constant + dt', 'time_constant - dt'),
    ('lpf state weight', SOURCE, '1.0f - weight_input', '1.0f + weight_input'),
    ('ramp step multiplication', RAMP, 'rate_max * dt', 'rate_max / dt'),
    ('ramp upper addition', RAMP, 'value_previous + span_step', 'value_previous - span_step'),
    ('ramp upper finite', RAMP, '!predicates::is_finite(value_upper)', 'std::isnan(value_upper)'),
    ('ramp branch equality', RAMP, 'value_command > value_upper', 'value_command >= value_upper'),
    ('ramp branch reversal', RAMP, 'value_command > value_upper', 'value_command < value_upper'),
    ('ramp lower subtraction', RAMP, 'value_previous - span_step', 'value_previous + span_step'),
    ('ramp lower finite', RAMP, '!predicates::is_finite(value_lower)', 'std::isnan(value_lower)'),
    ('deadzone sign policy', DEADZONE, 'const auto error_config = predicates::is_finite(range) ? SignalError::none : SignalError::invalid_configuration;', 'const auto error_config = range < 0.0f || !predicates::is_finite(range) ? SignalError::invalid_configuration : SignalError::none;'),
    ('deadzone input category', DEADZONE, 'SignalError::invalid_input', 'SignalError::invalid_state'),
]

if __name__ == '__main__':
    verify_suite('signal_numerics', ['signal/src/compatibility/check_input.cpp', SOURCE, RAMP, DEADZONE],
                 ['tests/signal_numerics_test.cpp'], ['signal/solver/check/numerics.hpp', 'signal/models/lpf/solver/check/numerics.hpp',
                  'signal/models/ramp/solver/check/numerics.hpp', 'signal/models/deadzone/solver/check/input.hpp'],
                 MUTATIONS, [SOURCE, RAMP, DEADZONE], 'Signal checks require finite-value checks')
