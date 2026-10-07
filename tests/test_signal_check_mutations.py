"""Signal finite classifications and positive-dt domain."""
from check_mutation_support import verify_suite

SOURCE = 'signal/src/compatibility/check_input.cpp'
MUTATIONS = []
for role in ('config', 'input', 'state', 'output'):
    MUTATIONS.append((role + ' finite', SOURCE, f'predicates::is_finite(value_{role})', f'!std::isnan(value_{role})'))
MUTATIONS += [
    ('dt zero', SOURCE, 'dt > 0.0f', 'dt >= 0.0f'),
    ('dt sign', SOURCE, 'dt > 0.0f', 'dt != 0.0f'),
    ('dt infinity', SOURCE, 'predicates::is_finite(dt)', '!std::isnan(dt)'),
    ('configuration error', SOURCE, 'SignalError::invalid_configuration', 'SignalError::invalid_input'),
    ('input error', SOURCE, 'SignalError::invalid_input', 'SignalError::invalid_state'),
    ('state error', SOURCE, 'SignalError::invalid_state', 'SignalError::invalid_input'),
    ('dt error', SOURCE, 'SignalError::invalid_dt', 'SignalError::invalid_input'),
    ('output error', SOURCE, 'SignalError::numerical_failure', 'SignalError::invalid_input'),
    ('finite sign policy', SOURCE, 'predicates::is_finite(value_config)', 'predicates::is_finite(value_config) && value_config >= 0.0f'),
]

if __name__ == '__main__':
    verify_suite('signal_checks', [SOURCE], ['tests/signal_checks_test.cpp'],
                 ['signal/solver/contracts/error.hpp', 'signal/solver/check/input.hpp'],
                 MUTATIONS, [SOURCE], 'Signal checks require finite-value checks')
