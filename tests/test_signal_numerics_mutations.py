"""Finite-domain errors and component-specific arithmetic/branch defects."""
from check_mutation_support import verify_suite

SOURCE = 'signal/lpf/solver/check/step.hpp'
RAMP = 'signal/ramp/solver/check/step.hpp'
LPF_CONFIG = 'signal/lpf/solver/check/configuration.hpp'
RAMP_CONFIG = 'signal/ramp/solver/check/configuration.hpp'
DEADZONE = 'signal/deadzone/solver/check/step.hpp'
DEADZONE_CONFIG = 'signal/deadzone/solver/check/configuration.hpp'
MUTATIONS = [
    ('configuration rejection', LPF_CONFIG, 'std::isfinite(time_constant)', '!std::isnan(time_constant)'),
    ('lpf config sign', LPF_CONFIG, 'time_constant >= 0.0f', 'time_constant > -2.0f'),
    ('ramp config sign', RAMP_CONFIG, 'rate_max >= 0.0f', 'rate_max > -2.0f'),
    ('lpf config composition', SOURCE, 'validate_configuration(time_constant)', 'SignalError::none'),
    ('ramp config composition', RAMP, 'validate_configuration(rate_max)', 'SignalError::none'),
    ('input rejection', SOURCE, '!std::isfinite(value_raw)', 'std::isfinite(value_raw)'),
    ('state rejection', SOURCE, '!std::isfinite(value_previous)', 'std::isfinite(value_previous)'),
    ('lpf denominator finite', SOURCE, '!std::isfinite(time_denominator)', 'std::isnan(time_denominator)'),
    ('lpf denominator addition', SOURCE, 'time_constant + dt', 'time_constant - dt'),
    ('lpf state weight', SOURCE, '1.0f - weight_input', '1.0f + weight_input'),
    ('ramp step multiplication', RAMP, 'rate_max * dt', 'rate_max / dt'),
    ('ramp upper addition', RAMP, 'value_previous + span_step', 'value_previous - span_step'),
    ('ramp upper finite', RAMP, '!std::isfinite(value_upper)', 'std::isnan(value_upper)'),
    ('ramp branch equality', RAMP, 'value_command > value_upper', 'value_command >= value_upper'),
    ('ramp branch reversal', RAMP, 'value_command > value_upper', 'value_command < value_upper'),
    ('ramp lower subtraction', RAMP, 'value_previous - span_step', 'value_previous + span_step'),
    ('ramp lower finite', RAMP, '!std::isfinite(value_lower)', 'std::isnan(value_lower)'),
    ('deadzone sign policy', DEADZONE_CONFIG, 'return std::isfinite(range) ? SignalError::none : SignalError::invalid_configuration;', 'return range < 0.0f || !std::isfinite(range) ? SignalError::invalid_configuration : SignalError::none;'),
    ('deadzone input category', DEADZONE, 'SignalError::invalid_input', 'SignalError::invalid_state'),
]

if __name__ == '__main__':
    verify_suite('signal_numerics', ['signal/shared/input_checks.hpp', SOURCE, RAMP, DEADZONE, DEADZONE_CONFIG, LPF_CONFIG, RAMP_CONFIG],
                 ['tests/signal_numerics_test.cpp'], ['signal/lpf/solver/check/step.hpp',
                  'signal/ramp/solver/check/step.hpp', 'signal/deadzone/solver/check/input.hpp'],
                 MUTATIONS, [SOURCE, RAMP, DEADZONE], 'Signal checks require finite-value checks')
