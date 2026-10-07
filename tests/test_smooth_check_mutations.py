"""Combined check field coverage, error categories and shared numeric guard defects."""
from check_mutation_support import verify_suite

SOURCE = 'planning/models/smooth_planner/solver/check/checks.cpp'
MUTATIONS = [
    ('rate configuration reject', SOURCE, 'error_rate != SignalError::none', 'error_rate == SignalError::none'),
    ('time configuration category', SOURCE, 'return predicates::is_finite(time_constant) ? SignalError::none : SignalError::invalid_configuration;', 'return predicates::is_finite(time_constant) ? SignalError::none : SignalError::invalid_input;'),
    ('state first field', SOURCE, 'predicates::is_finite(state.filter_first_)', 'predicates::is_finite(state.ramp_)'),
    ('state second field', SOURCE, 'predicates::is_finite(state.filter_second_)', 'predicates::is_finite(state.ramp_)'),
    ('state ramp category', SOURCE, 'predicates::is_finite(state.ramp_) ? SignalError::none : SignalError::invalid_state', 'predicates::is_finite(state.ramp_) ? SignalError::none : SignalError::numerical_failure'),
    ('candidate first field', SOURCE, 'predicates::is_finite(candidate.filter_first_)', 'predicates::is_finite(candidate.ramp_)'),
    ('candidate second field', SOURCE, 'predicates::is_finite(candidate.filter_second_)', 'predicates::is_finite(candidate.ramp_)'),
    ('candidate ramp category', SOURCE, 'predicates::is_finite(candidate.ramp_) ? SignalError::none : SignalError::numerical_failure', 'predicates::is_finite(candidate.ramp_) ? SignalError::none : SignalError::invalid_state'),
    ('request input category', SOURCE, 'predicates::is_finite(value_command) ? SignalError::none : SignalError::invalid_input', 'predicates::is_finite(value_command) ? SignalError::none : SignalError::invalid_state'),
    ('previous state provenance', SOURCE, 'validate_state(state_previous)', 'validate_state(state_candidate)'),
    ('dt category', SOURCE, 'predicates::is_finite(dt) && dt > 0.0f ? SignalError::none : SignalError::invalid_dt', 'predicates::is_finite(dt) && dt > 0.0f ? SignalError::none : SignalError::invalid_input'),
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
