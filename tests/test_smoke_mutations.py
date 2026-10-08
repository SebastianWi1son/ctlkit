"""Exact smoke anchors must detect arithmetic, history and lifecycle defects."""
from check_mutation_support import verify_suite

PID = 'pid/solver/pid.cpp'
TERMS = 'pid/core/terms.cpp'
LPF = 'signal/lpf/core/lpf.hpp'
RAMP = 'signal/ramp/core/ramp.hpp'
DEADZONE = 'signal/deadzone/core/deadzone.hpp'
SMOOTH = 'planning/smooth_planner/core/smooth_planner.hpp'
MUTATIONS = [
    ('Tustin coefficient', TERMS, 'cfg_.gains_.ki_ * dt * 0.5f * error_sum', 'cfg_.gains_.ki_ * dt * 0.25f * error_sum'),
    ('derivative sign', TERMS, 'const float factor = -cfg_.gains_.kd_', 'const float factor = cfg_.gains_.kd_'),
    ('integral clamp', TERMS, 'const float limited = constrainf(candidate, cfg_.limits_.i_range_);', 'const float limited = candidate;'),
    ('dt substitution', PID, 'if (next_status.dt_rejected_) { dt = 0.001f; }', 'if (next_status.dt_rejected_) { dt = 0.002f; }'),
    ('measurement history', PID, 'measure_prev_ = measure;', 'measure_prev_ = 0.0f;'),
    ('LPF coefficient', LPF, 'dt / (Tf_ + dt)', 'dt / (Tf_ + 2.0f * dt)'),
    ('Ramp upper', RAMP, 'out = prev_ + step;', 'out = prev_ - step;'),
    ('soft deadzone gain', DEADZONE, 'abs_error / range_', 'abs_error / (2.0f * range_)'),
    ('planner uniform injection', SMOOTH, 'f1_.set_state(x);', 'f1_.set_state(0.0f);'),
    ('planner reset', SMOOTH, 'f1_.reset();', ''),
]

if __name__ == '__main__':
    verify_suite('smoke', [PID, TERMS, 'pid/core/math.cpp',
                 'pid/solver/check/configuration.cpp', LPF, RAMP, DEADZONE, SMOOTH],
                 ['tests/smoke_test.cpp'], [LPF, RAMP, DEADZONE, SMOOTH, 'pid/pid.hpp'],
                 MUTATIONS, [PID, TERMS],
                 'PID numerical guards require finite-math assumptions to be disabled')
