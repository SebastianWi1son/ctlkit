"""SmoothPlanner complete snapshots, independent golden output and atomic faults."""
from check_mutation_support import ROOT, verify_suite
import argparse
from pathlib import Path
import subprocess
import tempfile

SOLVER = 'planning/smooth_planner/solver/smooth_planner_solver.hpp'
CONFIG = 'planning/smooth_planner/solver/check/configuration.hpp'
STEP = 'planning/smooth_planner/solver/check/step.hpp'
CORE = 'planning/smooth_planner/core/smooth_planner.hpp'
STATE = 'planning/smooth_planner/core/contracts/state.hpp'
RESULT = 'planning/smooth_planner/solver/contracts/result.hpp'
MUTATIONS = [
    ('rate configuration', CONFIG, 'signal::ramp::check::validate_configuration(rate_max)', '(static_cast<void>(rate_max), SignalError::none)'),
    ('filter configuration', CONFIG, 'signal::lpf::check::validate_configuration(time_constant)', '(static_cast<void>(time_constant), SignalError::none)'),
    ('ramp state finite', STEP, 'std::isfinite(state.ramp_)', 'true'),
    ('first state finite', STEP, 'std::isfinite(state.filter_first_)', 'true'),
    ('second state finite', STEP, 'std::isfinite(state.filter_second_)', 'true'),
    ('input category', STEP, 'return SignalError::invalid_input;', 'return SignalError::invalid_state;'),
    ('dt category', STEP, 'return SignalError::invalid_dt;', 'return SignalError::invalid_input;'),
    ('preflight skipped', SOLVER, 'if (error != signal::SignalError::none) { return failure(error); }', 'if (false) { return failure(error); }'),
    ('premature advancement', SOLVER, 'const auto error = check::validate_step(',
     'planner_.calc(cmd, dt); const auto error = check::validate_step('),
    ('state commit', SOLVER, 'planner_ = candidate;', '(void)candidate;'),
    ('snapshot injection', SOLVER, 'planner_.set_state(state);', '(void)state;'),
    ('uniform injection', SOLVER, 'State{value, value, value}', 'State{value, value, 0.0f}'),
    ('second snapshot read', CORE, 'f2_.get_state()', 'f1_.get_state()'),
    ('failure visibility', SOLVER, 'return {std::numeric_limits<float>::quiet_NaN(), error};', 'return {0.0f, error};'),
    ('reset history', SOLVER, 'void reset() { planner_.reset(); }', 'void reset() {}'),
    ('unavailable result', RESULT, 'float value_ = std::numeric_limits<float>::quiet_NaN();', 'float value_ = 0.0f;'),
]


def verify_faults(cxx):
    core = (ROOT / CORE).read_text()
    solver = (ROOT / SOLVER).read_text()
    anchor = 'return f2_.calc(f1_.calc(ramped, dt), dt);'
    faults = [
        ('nonfinite core output',
         'f2_.calc(f1_.calc(ramped, dt), dt); return std::numeric_limits<float>::quiet_NaN();',
         '!std::isfinite(value)'),
        ('nonfinite candidate history',
         'const float value = f2_.calc(f1_.calc(ramped, dt), dt); '
         'f1_.set_state(std::numeric_limits<float>::quiet_NaN()); return value;',
         'check::detail::validate_state(candidate.get_state()) != signal::SignalError::none'),
    ]
    if core.count(anchor) != 1:
        raise RuntimeError('stale core fault anchor')
    with tempfile.TemporaryDirectory(prefix='ctlkit_smooth_solver_faults_') as temporary:
        directory = Path(temporary)
        core_shadow, solver_shadow = directory / CORE, directory / SOLVER
        core_shadow.parent.mkdir(parents=True)
        solver_shadow.parent.mkdir(parents=True)
        for label, replacement, guard in faults:
            if solver.count(guard) != 1:
                raise RuntimeError(f'{label}: stale guard anchor')
            core_shadow.write_text('#include <limits>\n' + core.replace(anchor, replacement))
            for broken in (False, True):
                solver_shadow.write_text(solver.replace(guard, 'false') if broken else solver)
                executable = directory / 'probe'
                compiled = subprocess.run([cxx, '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                    '-I', str(directory), '-I', str(ROOT), str(ROOT / 'tests/smooth_solver_fault_test.cpp'),
                    '-o', str(executable)], capture_output=True, text=True)
                if compiled.returncode:
                    raise RuntimeError(f'{label}: compile failure is not detection\n{compiled.stderr}')
                result = subprocess.run([executable], capture_output=True, text=True)
                if result.returncode != (1 if broken else 0):
                    raise RuntimeError(f'{label}: unexpected exit {result.returncode}\n{result.stdout}{result.stderr}')
            print(f'{label}: prescribed fault rejected; guard defect detected', flush=True)


if __name__ == '__main__':
    verify_suite('smooth_solver', [SOLVER, CONFIG, STEP, CORE, STATE, RESULT],
                 ['tests/smooth_solver_test.cpp'], [SOLVER, CONFIG, STEP, CORE, STATE, RESULT],
                 MUTATIONS, [SOLVER, CONFIG, STEP],
                 'ctlkit predicates require finite-value checks', [ROOT / 'tests/golden/planner_step.csv'])
    parser = argparse.ArgumentParser()
    parser.add_argument('--cxx', default='g++')
    verify_faults(parser.parse_args().cxx)
