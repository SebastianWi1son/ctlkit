"""SmoothPlanner complete snapshots, independent golden output, spec-formula bits and atomic faults."""
import argparse

from check_mutation_support import ROOT, verify_guard_faults, verify_suite

SOLVER = 'planning/smooth_planner/solver/smooth_planner_solver.hpp'
CONFIG = 'planning/smooth_planner/solver/check/configuration.hpp'
STEP = 'planning/smooth_planner/solver/check/step.hpp'
CORE = 'planning/smooth_planner/core/smooth_planner.hpp'
STATE = 'planning/smooth_planner/core/contracts/state.hpp'
RESULT = 'planning/smooth_planner/solver/contracts/result.hpp'
LPF = 'signal/lpf/core/lpf.hpp'
PREPARE = 'if (dt != coefficient_dt_) {'
OVERFLOW = '            if (!std::isfinite(planner_.get_time_constant() + dt))'
COMMIT = 'planner_.set_state(State{value_ramp, value_first, value_second});'
MUTATIONS = [
    ('rate configuration', CONFIG, 'signal::ramp::check::validate_configuration(rate_max)', '(static_cast<void>(rate_max), SignalError::none)'),
    ('filter configuration', CONFIG, 'signal::lpf::check::validate_configuration(time_constant)', '(static_cast<void>(time_constant), SignalError::none)'),
    ('ramp state finite', STEP, 'std::isfinite(state.ramp_)', 'true'),
    ('first state finite', STEP, 'std::isfinite(state.filter_first_)', 'true'),
    ('second state finite', STEP, 'std::isfinite(state.filter_second_)', 'true'),
    ('standalone input category', STEP, 'return SignalError::invalid_input;', 'return SignalError::invalid_state;'),
    ('standalone dt category', STEP, 'return SignalError::invalid_dt;', 'return SignalError::invalid_input;'),
    ('input finite', SOLVER, 'if (!std::isfinite(cmd))', 'if (false)'),
    ('dt finite', SOLVER, 'if (!std::isfinite(dt) || dt <= 0.0f)', 'if (dt <= 0.0f)'),
    ('dt sign', SOLVER, 'dt <= 0.0f', 'dt < 0.0f'),
    ('denominator overflow', SOLVER, '!std::isfinite(planner_.get_time_constant() + dt)', 'false'),
    ('factors kept across dt change', SOLVER, PREPARE, 'if (coefficient_dt_ == 0.0f) {'),
    ('factors never prepared', SOLVER, PREPARE, 'if (false) {'),
    ('rejected dt remembered', SOLVER, OVERFLOW, '            coefficient_dt_ = dt;\n' + OVERFLOW),
    ('span without dt', SOLVER, 'span_ = planner_.get_max_rate() * dt;', 'span_ = planner_.get_max_rate();'),
    ('upper bound overflow', SOLVER, 'if (!std::isfinite(upper))', 'if (false)'),
    ('lower bound overflow', SOLVER, 'if (!std::isfinite(lower))', 'if (false)'),
    ('upper comparison inclusive', SOLVER, 'if (cmd > upper) {', 'if (cmd >= upper) {'),
    ('lower clamp dropped', SOLVER, '{ value_ramp = lower; }', '{ value_ramp = cmd; }'),
    ('second stage input', SOLVER, 'step(coefficients_, value_first, previous.filter_second_)',
     'step(coefficients_, value_ramp, previous.filter_second_)'),
    ('second stage history', SOLVER, 'value_first, previous.filter_second_', 'value_first, previous.filter_first_'),
    ('stage commit', SOLVER, COMMIT, 'planner_.set_state(State{value_ramp, value_first, value_first});'),
    ('commit skipped', SOLVER, COMMIT, '(void)value_ramp;'),
    ('snapshot injection', SOLVER, 'planner_.set_state(state);', '(void)state;'),
    ('uniform injection', SOLVER, 'State{value, value, value}', 'State{value, value, 0.0f}'),
    ('second snapshot read', CORE, 'f2_.get_state()', 'f1_.get_state()'),
    ('failure visibility', SOLVER, 'return {std::numeric_limits<float>::quiet_NaN(), error};', 'return {0.0f, error};'),
    ('reset history', SOLVER, 'void reset() { planner_.reset(); }', 'void reset() {}'),
    ('unavailable result', RESULT, 'float value_ = std::numeric_limits<float>::quiet_NaN();', 'float value_ = 0.0f;'),
]
FAULTS = [
    ('nonfinite filter step',
     {LPF: ('return coefficients.alpha_ * raw + coefficients.keep_ * previous;',
            'static_cast<void>(coefficients); static_cast<void>(raw); static_cast<void>(previous); '
            'return std::numeric_limits<float>::quiet_NaN();')},
     SOLVER, ('if (!std::isfinite(value_second))', 'if (false)')),
]


if __name__ == '__main__':
    verify_suite('smooth_solver', [SOLVER, CONFIG, STEP, CORE, STATE, RESULT],
                 ['tests/smooth_solver_test.cpp'], [SOLVER, CONFIG, STEP, CORE, STATE, RESULT],
                 MUTATIONS, [SOLVER, CONFIG, STEP],
                 'ctlkit predicates require finite-value checks', [ROOT / 'tests/golden/planner_step.csv'])
    parser = argparse.ArgumentParser()
    parser.add_argument('--cxx', default='g++')
    verify_guard_faults(parser.parse_args().cxx, 'smooth_solver', 'tests/smooth_solver_fault_test.cpp', FAULTS)
