"""Each mutant must compile and fail independent numerical/property tests."""
from pathlib import Path
import argparse
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent.parent
CORE = 'planning/trapezoid/core/plan/profile_construction.cpp'
UNITS = [
    'planning/trapezoid/core/planner.cpp', CORE,
    'planning/trapezoid/core/evaluate/phase_reference.cpp',
    'planning/trapezoid/solver/trapezoid_solver.cpp',
    'planning/trapezoid/solver/solve/plan.cpp',
    'planning/trapezoid/solver/check/evaluate_numerics.cpp',
    'planning/trapezoid/solver/check/plan_numerics.cpp',
    'planning/trapezoid/solver/check/plan_timing.cpp',
]
MUTANTS = [
    ('skip strict acceleration bound',
     '!std::isfinite(peak) || peak > rate_max',
     '!std::isfinite(peak)'),
    ('cruise area divided by wrong speed',
     '(cruise_square_actual / rate_peak) / accel_max',
     '(cruise_square_actual * rate_peak) / accel_max'),
    ('discard shared phase position',
     'phase_start.accel_ = next_accel;',
     'phase_start.value_ = 0.0f; phase_start.accel_ = next_accel;'),
    ('wrong braking duration',
     'duration_brake = rate_peak / accel_max;',
     'duration_brake = rate_peak / rate_max;'),
]

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cxx', default='g++')
    args = parser.parse_args()
    source = (ROOT/CORE).read_text()
    flags = [args.cxx, '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror', '-I', str(ROOT)]
    with tempfile.TemporaryDirectory(prefix='ctlkit_bounded_mutants_') as temp:
        directory = Path(temp)
        for name, before, after in [('baseline', '', ''), *MUTANTS]:
            unit = ROOT/CORE
            if name != 'baseline':
                if source.count(before) != 1: raise RuntimeError(f'stale anchor: {name}')
                unit = directory/'mutated.cpp'
                unit.write_text(source.replace(before, after))
            command = flags + ['-I', str((ROOT/CORE).parent)]
            command += [str(unit if path == CORE else ROOT/path) for path in UNITS]
            binary = directory/'probe'
            result = subprocess.run(command+[str(ROOT/'tests/trapezoid_rounding_test.cpp'), '-o', str(binary)], capture_output=True, text=True)
            if result.returncode: raise RuntimeError(f'{name}: compile failure DOES NOT count\n{result.stderr}')
            result = subprocess.run([str(binary), str(ROOT/'tests/golden/trapezoid_rounding/cases.csv')], capture_output=True, text=True)
            expected = 0 if name == 'baseline' else 1
            if result.returncode != expected: raise RuntimeError(f'{name}: expected {expected}, got {result.returncode}\n{result.stdout}{result.stderr}')
            print(f'{name}: '+('passed' if expected == 0 else 'compiled and detected'), flush=True)
    return 0

if __name__ == '__main__': raise SystemExit(main())
