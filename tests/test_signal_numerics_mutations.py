"""Finite-domain errors and component-specific arithmetic/branch defects."""
from check_mutation_support import verify_suite

SOURCE = 'signal/lpf/solver/check/numerics.hpp'
RAMP = 'signal/ramp/solver/check/numerics.hpp'
DEADZONE = 'signal/deadzone/solver/check/input.hpp'
MUTATIONS = [
    ('configuration rejection', SOURCE, '!predicates::is_finite(value_config)', 'predicates::is_finite(value_config)'),
    ('input rejection', SOURCE, '!predicates::is_finite(value_input)', 'predicates::is_finite(value_input)'),
    ('state rejection', SOURCE, '!predicates::is_finite(value_state)', 'predicates::is_finite(value_state)'),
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
    verify_suite('signal_numerics', ['signal/shared/input_checks.hpp', SOURCE, RAMP, DEADZONE],
                 ['tests/signal_numerics_test.cpp'], ['signal/lpf/solver/check/numerics.hpp',
                  'signal/ramp/solver/check/numerics.hpp', 'signal/deadzone/solver/check/input.hpp'],
                 MUTATIONS, [SOURCE, RAMP, DEADZONE], 'Signal checks require finite-value checks')
