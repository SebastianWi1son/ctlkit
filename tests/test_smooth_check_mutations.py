"""Combined check field coverage, error categories and shared numeric guard defects."""
from check_mutation_support import verify_suite

SOURCE = 'planning/smooth_planner/solver/check/checks.hpp'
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
    ('ramp guard bypass', SOURCE, 'ctl::signal::ramp::check::validate_numerics(rate_max, value_command,', 'ctl::signal::ramp::check::validate_numerics(0.0f, value_command,'),
    ('shared filter time constant', SOURCE, '    const auto error_first = ctl::signal::lpf::check::validate_numerics(time_constant, state_candidate.ramp_,', '    time_constant = 0.0f;\n    const auto error_first = ctl::signal::lpf::check::validate_numerics(time_constant, state_candidate.ramp_,'),
]

if __name__ == '__main__':
    verify_suite('smooth_checks', ['signal/shared/input_checks.hpp',
                 'signal/lpf/solver/check/numerics.hpp',
                 'signal/ramp/solver/check/numerics.hpp',
                 'signal/deadzone/solver/check/input.hpp', SOURCE], ['tests/smooth_checks_test.cpp'],
                 ['planning/smooth_planner/solver/contracts/stage_values.hpp',
                  'planning/smooth_planner/solver/check/checks.hpp'], MUTATIONS,
                 ['signal/shared/input_checks.hpp', 'signal/lpf/solver/check/numerics.hpp'],
                 'Signal checks require finite-value checks')
