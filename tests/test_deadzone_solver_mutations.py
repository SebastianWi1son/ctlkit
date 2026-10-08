"""Deadzone golden output, stateless faults and compatibility-domain defects."""
from check_mutation_support import ROOT, verify_suite
import argparse
from pathlib import Path
import subprocess
import tempfile

SOLVER = 'signal/deadzone/solver/deadzone_solver.hpp'
CONFIG = 'signal/deadzone/solver/check/configuration.hpp'
STEP = 'signal/deadzone/solver/check/step.hpp'
INPUT = 'signal/deadzone/solver/check/input.hpp'
CORE = 'signal/deadzone/core/deadzone.hpp'
RESULT = 'signal/deadzone/solver/contracts/result.hpp'
MUTATIONS = [
    ('configuration finite', CONFIG, 'std::isfinite(range)', '!std::isnan(range)'),
    ('negative range policy', CONFIG, 'return std::isfinite(range) ? SignalError::none : SignalError::invalid_configuration;',
     'return std::isfinite(range) && range >= 0.0f ? SignalError::none : SignalError::invalid_configuration;'),
    ('configuration cache', SOLVER, 'error_configuration_(check::validate_configuration(range))', 'error_configuration_(SignalError::none)'),
    ('configuration error priority', SOLVER, 'return failure(error_configuration_);', 'return failure(SignalError::invalid_input);'),
    ('standalone configuration priority', STEP, 'return error_configuration;', 'return SignalError::invalid_input;'),
    ('input category', STEP, 'SignalError::invalid_input', 'SignalError::invalid_state'),
    ('mode forwarding', SOLVER, 'deadzone_(range, soft)', 'deadzone_(range, (static_cast<void>(soft), true))'),
    ('core bypass', SOLVER, 'const float value = deadzone_.calc(value_error);', 'const float value = value_error;'),
    ('boundary inclusivity', CORE, 'abs_error < range_', 'abs_error <= range_'),
    ('failure visibility', SOLVER, 'return {std::numeric_limits<float>::quiet_NaN(), error};', 'return {0.0f, error};'),
    ('unavailable result', RESULT, 'float value_ = std::numeric_limits<float>::quiet_NaN();', 'float value_ = 0.0f;'),
]


def verify_fault(cxx):
    core = (ROOT / CORE).read_text()
    solver = (ROOT / SOLVER).read_text()
    anchor = 'return error;'
    guard = '!std::isfinite(value)'
    if core.count(anchor) != 1 or solver.count(guard) != 1:
        raise RuntimeError('stale fault/guard anchor')
    # A prescribed failure is injected after the ordinary soft/hard branch;
    # choose an outside-band input so it necessarily reaches this return.
    replacement = 'return std::numeric_limits<float>::quiet_NaN();'
    with tempfile.TemporaryDirectory(prefix='ctlkit_deadzone_solver_fault_') as temporary:
        directory = Path(temporary)
        core_shadow, solver_shadow = directory / CORE, directory / SOLVER
        core_shadow.parent.mkdir(parents=True)
        solver_shadow.parent.mkdir(parents=True)
        core_shadow.write_text('#include <limits>\n' + core.replace(anchor, replacement))
        for broken in (False, True):
            solver_shadow.write_text(solver.replace(guard, 'false') if broken else solver)
            executable = directory / 'probe'
            compiled = subprocess.run([cxx, '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                '-I', str(directory), '-I', str(ROOT), str(ROOT / 'tests/deadzone_solver_fault_test.cpp'),
                '-o', str(executable)], capture_output=True, text=True)
            if compiled.returncode:
                raise RuntimeError(f'output guard: compile failure is not detection\n{compiled.stderr}')
            result = subprocess.run([executable], capture_output=True, text=True)
            if result.returncode != (1 if broken else 0):
                raise RuntimeError(f'output guard: unexpected exit {result.returncode}\n{result.stdout}{result.stderr}')
        print('nonfinite core output: prescribed fault rejected; guard defect detected', flush=True)


if __name__ == '__main__':
    verify_suite('deadzone_solver', [SOLVER, CONFIG, STEP, INPUT, CORE, RESULT],
                 ['tests/deadzone_solver_test.cpp'], [SOLVER, CONFIG, STEP, INPUT, CORE, RESULT],
                 MUTATIONS, [SOLVER, CONFIG, STEP, INPUT],
                 'ctlkit predicates require finite-value checks',
                 [ROOT / f'tests/golden/deadzone_{mode}.csv' for mode in ('soft', 'hard', 'disabled')])
    parser = argparse.ArgumentParser()
    parser.add_argument('--cxx', default='g++')
    verify_fault(parser.parse_args().cxx)
