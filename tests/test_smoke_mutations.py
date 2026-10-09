"""Exact smoke anchors must detect arithmetic, history and lifecycle defects."""
from check_mutation_support import verify_suite

PID = 'pid/solver/pid_solver.cpp'
PERIOD = 'pid/solver/check/period.hpp'
CORE = 'pid/core/pid.cpp'
DERIVATIVE = 'pid/core/terms/derivative.hpp'
INTEGRAL = 'pid/core/terms/integral.hpp'
LPF = 'signal/lpf/core/lpf.hpp'
RAMP = 'signal/ramp/core/ramp.hpp'
DEADZONE = 'signal/deadzone/core/deadzone.hpp'
SMOOTH = 'planning/smooth_planner/core/smooth_planner.hpp'
MUTATIONS = [
    ('Tustin coefficient', INTEGRAL, 'gains.ki_ * input.dt_ * 0.5f * error_sum', 'gains.ki_ * input.dt_ * 0.25f * error_sum'),
    ('derivative sign', DERIVATIVE, 'const float factor = -gains.kd_', 'const float factor = gains.kd_'),
    ('integral clamp', INTEGRAL, 'const float integral_limited = detail::clamp_value(integral_requested, limits.i_range_);', 'const float integral_limited = integral_requested;'),
    ('dt substitution', PERIOD, 'return {policy.dt_fallback_, Error::none, true};', 'return {2.0f * policy.dt_fallback_, Error::none, true};'),
    ('measurement history', CORE, 'candidate.history_ = {integral.value_, error, input.measure_, term_derivative, output};', 'candidate.history_ = {integral.value_, error, 0.0f, term_derivative, output};'),
    ('LPF coefficient', LPF, 'dt / (Tf_ + dt)', 'dt / (Tf_ + 2.0f * dt)'),
    ('Ramp upper', RAMP, 'out = prev_ + step;', 'out = prev_ - step;'),
    ('soft deadzone gain', DEADZONE, 'abs_error / range_', 'abs_error / (2.0f * range_)'),
    ('planner uniform injection', SMOOTH, 'f1_.set_state(x);', 'f1_.set_state(0.0f);'),
    ('planner reset', SMOOTH, 'f1_.reset();', ''),
]

if __name__ == '__main__':
    verify_suite('smoke', [PID, CORE, DERIVATIVE, INTEGRAL, LPF, RAMP, DEADZONE, SMOOTH, PERIOD],
                 ['tests/smoke_test.cpp'], [LPF, RAMP, DEADZONE, SMOOTH, 'pid/solver/pid_solver.hpp'],
                 MUTATIONS, [PID, CORE],
                 'ctlkit predicates require finite-value checks')
