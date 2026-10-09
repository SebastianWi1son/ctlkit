"""Compile real selector defects and require numerical/property tests to fail."""
from pathlib import Path
import argparse
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent.parent
SOURCE = 'planning/trapezoid/core/math/numerics.hpp'
OTHER_UNITS = [
    'planning/trapezoid/core/plan/profile_construction.cpp',
    'planning/trapezoid/core/evaluate/phase_reference.cpp',
    'planning/trapezoid/core/planner.cpp',
    'planning/trapezoid/solver/trapezoid_solver.cpp',
    'planning/trapezoid/solver/solve/plan.cpp',
    'planning/trapezoid/solver/check/evaluate_numerics.cpp',
    'planning/trapezoid/solver/check/plan_numerics.cpp',
    'planning/trapezoid/solver/check/plan_timing.cpp',
]
MUTANTS = [
    ('insufficient search rounds', 'step < 31', 'step < 15'),
    ('lower midpoint stalls', '(upper_bits - lower_bits + 1U) / 2U', '(upper_bits - lower_bits) / 2U'),
    ('inverted predicate', 'if (accepts(middle))', 'if (!accepts(middle))'),
    ('unchecked upper time', 'if (accepts(upper))', 'if ((static_cast<void>(accepts), true))'),
    ('empty set default fallback', 'if (!accepts(0.0f)) { return false; }', 'if (!accepts(0.0f)) { selected = 0.0f; return true; }'),
    ('excludes exact safe boundary', 'lower_bits = middle_bits;', 'lower_bits = middle_bits - 1U;'),
]

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cxx', default='g++')
    args = parser.parse_args()
    original = (ROOT/SOURCE).read_text()
    with tempfile.TemporaryDirectory(prefix='ctlkit_selector_mutations_') as temporary:
        folder = Path(temporary)
        changed = folder/SOURCE
        changed.parent.mkdir(parents=True)
        flags = [args.cxx, '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror', '-I', str(folder), '-I', str(ROOT), '-I', str((ROOT/SOURCE).parent)]
        for name, before, after in [('baseline', '', ''), *MUTANTS]:
            if before and original.count(before) != 1: raise RuntimeError(f'stale mutation: {name}')
            changed.write_text(original.replace(before, after) if before else original)
            binary = folder/'selector-test'
            compiled = subprocess.run(flags+[str(ROOT/'tests/trapezoid_duration_selector_test.cpp'), *[str(ROOT/unit) for unit in OTHER_UNITS], '-o', str(binary)], capture_output=True, text=True)
            if compiled.returncode: raise RuntimeError(f'{name}: compile failure is NOT detection\n{compiled.stderr}')
            tested = subprocess.run([str(binary)], capture_output=True, text=True)
            expected = 0 if name == 'baseline' else 1
            if tested.returncode != expected: raise RuntimeError(f'{name}: wanted {expected}, got {tested.returncode}\n{tested.stdout}{tested.stderr}')
            print(name+(': passed' if expected == 0 else ': compiled and detected'), flush=True)
    return 0

if __name__ == '__main__': raise SystemExit(main())
