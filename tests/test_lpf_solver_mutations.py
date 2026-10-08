"""LPF guarded calls: independent goldens, lifecycle properties and compiled defects."""
from check_mutation_support import ROOT, verify_suite

SOLVER = 'signal/lpf/solver/lpf_solver.hpp'
CONFIGURATION = 'signal/lpf/solver/check/configuration.hpp'
RESULT = 'signal/lpf/solver/contracts/result.hpp'
MUTATIONS = [
    ('configuration sign', CONFIGURATION, 'time_constant >= 0.0f', 'time_constant > -2.0f'),
    ('injection finite', SOLVER, '!std::isfinite(value)) { return SignalError::invalid_state; }',
     'std::isnan(value)) { return SignalError::invalid_state; }'),
    ('state commit', SOLVER, 'filter_ = candidate;', '(void)candidate;'),
    ('failure visibility', SOLVER, 'return {std::numeric_limits<float>::quiet_NaN(), error};',
     'return {0.0f, error};'),
    ('reset history', SOLVER, 'void reset() { filter_.reset(); }', 'void reset() {}'),
    ('unavailable result', RESULT, 'float value_ = std::numeric_limits<float>::quiet_NaN();',
     'float value_ = 0.0f;'),
]

if __name__ == '__main__':
    verify_suite('lpf_solver', [SOLVER, CONFIGURATION, RESULT], ['tests/lpf_solver_test.cpp'],
                 [SOLVER, CONFIGURATION, RESULT], MUTATIONS, [SOLVER],
                 'ctlkit predicates require finite-value checks',
                 [ROOT / 'tests/golden/lpf_step.csv', ROOT / 'tests/golden/lpf_passthrough.csv'])
