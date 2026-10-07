"""Combined check field coverage, error categories and shared numeric guard defects."""
from check_mutation_support import verify_suite

SOURCE = 'planning/models/smooth_planner/solver/check/checks.cpp'
MUTATIONS = [
    ('rate configuration reject', SOURCE, 'error_rate != SignalError::none', 'error_rate == SignalError::none'),
    ('time configuration category', SOURCE, 'sc::validate_configuration_finite(time_constant);', 'sc::validate_input(time_constant);'),
    ('state first field', SOURCE, 'sc::validate_state(state.filter_first_)', 'sc::validate_state(state.ramp_)'),
    ('state second field', SOURCE, 'sc::validate_state(state.filter_second_)', 'sc::validate_state(state.ramp_)'),
    ('state ramp category', SOURCE, 'sc::validate_state(state.ramp_)', 'sc::validate_output(state.ramp_)'),
    ('candidate first field', SOURCE, 'sc::validate_output(candidate.filter_first_)', 'sc::validate_output(candidate.ramp_)'),
    ('candidate second field', SOURCE, 'sc::validate_output(candidate.filter_second_)', 'sc::validate_output(candidate.ramp_)'),
    ('candidate ramp category', SOURCE, 'sc::validate_output(candidate.ramp_)', 'sc::validate_state(candidate.ramp_)'),
    ('request input category', SOURCE, 'sc::validate_input(value_command)', 'sc::validate_state(value_command)'),
    ('previous state provenance', SOURCE, 'validate_state(state_previous)', 'validate_state(state_candidate)'),
    ('dt category', SOURCE, 'sc::validate_dt(dt)', 'sc::validate_input(dt)'),
    ('candidate error reject', SOURCE, 'error_candidate != SignalError::none', 'error_candidate == SignalError::none'),
    ('ramp guard bypass', SOURCE, 'sc::validate_ramp_numerics(rate_max, value_command,', 'sc::validate_ramp_numerics(0.0f, value_command,'),
    ('shared filter time constant', SOURCE, '    const auto error_first = sc::validate_lpf_numerics(time_constant, state_candidate.ramp_,', '    time_constant = 0.0f;\n    const auto error_first = sc::validate_lpf_numerics(time_constant, state_candidate.ramp_,'),
]

if __name__ == '__main__':
    verify_suite('smooth_checks', ['signal/src/compatibility/check_input.cpp',
                 'signal/src/models/lpf/solver/check/numerics.cpp',
                 'signal/src/models/ramp/solver/check/numerics.cpp',
                 'signal/src/models/deadzone/solver/check/input.cpp', SOURCE], ['tests/smooth_checks_test.cpp'],
                 ['planning/smooth_planner/solver/contracts/stage_values.hpp',
                  'planning/models/smooth_planner/solver/check/checks.hpp'], MUTATIONS,
                 ['signal/src/compatibility/check_input.cpp', 'signal/src/models/lpf/solver/check/numerics.cpp'],
                 'Signal checks require finite-value checks')
