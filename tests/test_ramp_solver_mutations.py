"""Ramp guarded calls: independent goldens, lifecycle and branch properties."""
from check_mutation_support import ROOT, verify_suite

SOLVER = 'signal/ramp/solver/ramp_solver.hpp'
CONFIGURATION = 'signal/ramp/solver/check/configuration.hpp'
RESULT = 'signal/ramp/solver/contracts/result.hpp'
MUTATIONS = [
    ('configuration sign', CONFIGURATION, 'rate_max >= 0.0f', 'rate_max > -2.0f'),
    ('injection finite', SOLVER, '!std::isfinite(value)) { return SignalError::invalid_state; }',
     'std::isnan(value)) { return SignalError::invalid_state; }'),
    ('injection stored', SOLVER, 'ramp_.set_state(value);', '(void)value;'),
    ('state commit', SOLVER, 'ramp_ = candidate;', '(void)candidate;'),
    ('failure visibility', SOLVER, 'return { std::numeric_limits<float>::quiet_NaN(), error };',
     'return { 0.0f, error };'),
    ('reset history', SOLVER, 'void reset() { ramp_.reset(); }', 'void reset() {}'),
    ('unavailable result', RESULT, 'float value_ = std::numeric_limits<float>::quiet_NaN();',
     'float value_ = 0.0f;'),
    ('step rejection', SOLVER, 'if (error != SignalError::none)', 'if (false)'),
]

if __name__ == '__main__':
    verify_suite('ramp_solver', [SOLVER, CONFIGURATION, RESULT], ['tests/ramp_solver_test.cpp'],
                 [SOLVER, CONFIGURATION, RESULT], MUTATIONS, [SOLVER],
                 'ctlkit predicates require finite-value checks',
                 [ROOT / 'tests/golden/ramp_rate_limit.csv', ROOT / 'tests/golden/ramp_frozen.csv'])
