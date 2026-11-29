"""LPF guarded calls: independent goldens, spec-formula bits, error twin and compiled defects."""
import argparse

from check_mutation_support import ROOT, verify_guard_faults, verify_suite

SOLVER = 'signal/lpf/solver/lpf_solver.hpp'
CORE = 'signal/lpf/core/lpf.hpp'
CONFIGURATION = 'signal/lpf/solver/check/configuration.hpp'
RESULT = 'signal/lpf/solver/contracts/result.hpp'
PREPARE = 'if (dt != coefficient_dt_) {'
OVERFLOW = '            if (!std::isfinite(filter_.get_time_constant() + dt))'
COMMIT = 'filter_.set_state(value);\n        return {value, SignalError::none};'
STEP = 'return coefficients.alpha_ * raw + coefficients.keep_ * previous;'
MUTATIONS = [
    ('configuration sign', CONFIGURATION, 'time_constant >= 0.0f', 'time_constant > -2.0f'),
    ('input finite', SOLVER, 'if (!std::isfinite(raw))', 'if (false)'),
    ('dt finite', SOLVER, 'if (!std::isfinite(dt) || dt <= 0.0f)', 'if (dt <= 0.0f)'),
    ('dt sign', SOLVER, 'dt <= 0.0f', 'dt < 0.0f'),
    ('denominator overflow', SOLVER, '!std::isfinite(filter_.get_time_constant() + dt)', 'false'),
    ('weights kept across dt change', SOLVER, PREPARE, 'if (coefficient_dt_ == 0.0f) {'),
    ('weights never prepared', SOLVER, PREPARE, 'if (false) {'),
    ('rejected dt remembered', SOLVER, OVERFLOW, '            coefficient_dt_ = dt;\n' + OVERFLOW),
    ('state commit', SOLVER, COMMIT, '(void)value;\n        return {value, SignalError::none};'),
    ('injection finite', SOLVER, '!std::isfinite(value)) { return SignalError::invalid_state; }',
     'std::isnan(value)) { return SignalError::invalid_state; }'),
    ('failure visibility', SOLVER, 'return {std::numeric_limits<float>::quiet_NaN(), error};',
     'return {0.0f, error};'),
    ('reset history', SOLVER, 'void reset() { filter_.reset(); }', 'void reset() {}'),
    ('unavailable result', RESULT, 'float value_ = std::numeric_limits<float>::quiet_NaN();',
     'float value_ = 0.0f;'),
    ('input weight reassociated', CORE, 'const float alpha = dt / (time_constant + dt);',
     'const float alpha = 1.0f / (time_constant / dt + 1.0f);'),
    ('state weight reassociated', CORE, 'return {alpha, 1.0f - alpha};',
     'return {alpha, time_constant / (time_constant + dt)};'),
    ('state weight dropped', CORE, STEP, 'return coefficients.alpha_ * raw + previous;'),
]
FAULTS = [
    ('nonfinite filter step',
     {CORE: (STEP, 'static_cast<void>(coefficients); static_cast<void>(raw); static_cast<void>(previous); '
                   'return std::numeric_limits<float>::quiet_NaN();')},
     SOLVER, ('if (!std::isfinite(value)) { return failure(', 'if (false) { return failure(')),
]

if __name__ == '__main__':
    verify_suite('lpf_solver', [SOLVER, CORE, CONFIGURATION, RESULT], ['tests/lpf_solver_test.cpp'],
                 [SOLVER, CORE, CONFIGURATION, RESULT], MUTATIONS, [SOLVER],
                 'ctlkit predicates require finite-value checks',
                 [ROOT / 'tests/golden/lpf_step.csv', ROOT / 'tests/golden/lpf_passthrough.csv'])
    parser = argparse.ArgumentParser()
    parser.add_argument('--cxx', default='g++')
    verify_guard_faults(parser.parse_args().cxx, 'lpf_solver', 'tests/lpf_solver_fault_test.cpp', FAULTS)
