"""LTO must expose the loss of canonical binary32 phase arithmetic."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent.parent
MATH = 'planning/trapezoid/core/math/numerics.hpp'
UNITS = [
    'planning/trapezoid/core/planner.cpp',
    'planning/trapezoid/core/plan/profile_construction.cpp',
    'planning/trapezoid/core/evaluate/phase_reference.cpp',
    'planning/trapezoid/solver/trapezoid_solver.cpp',
    'planning/trapezoid/solver/solve/plan.cpp',
    'planning/trapezoid/solver/check/evaluate_numerics.cpp',
    'planning/trapezoid/solver/check/plan_numerics.cpp',
    'planning/trapezoid/solver/check/plan_timing.cpp',
]
original = (ROOT/MATH).read_text()
assert original.count('volatile float') == 4
with tempfile.TemporaryDirectory(prefix='ctlkit_rounding_mutation_') as temporary:
    folder = Path(temporary)
    changed = folder/MATH
    changed.parent.mkdir(parents=True)
    flags = ['g++', '-std=c++17', '-O3', '-flto', '-march=native', '-ffp-contract=fast', '-Wall', '-Wextra', '-Werror', '-I', str(folder), '-I', str(ROOT)]
    for label, source, expected in [
        ('baseline canonical arithmetic', original, 0),
        ('removed rounding checkpoints', original.replace('volatile float', 'float'), 1),
    ]:
        changed.write_text(source)
        binary = folder/'probe'
        compiled = subprocess.run(flags+[str(ROOT/'tests/trapezoid_rounding_test.cpp'), *[str(ROOT/unit) for unit in UNITS], '-o', str(binary)], capture_output=True, text=True)
        if compiled.returncode: raise RuntimeError(f'{label}: compile failure does NOT count\n{compiled.stderr}')
        tested = subprocess.run([str(binary), str(ROOT/'tests/golden/trapezoid_rounding/cases.csv')], capture_output=True, text=True)
        if tested.returncode != expected: raise RuntimeError(f'{label}: wanted {expected}, got {tested.returncode}\n{tested.stdout}{tested.stderr}')
        print(label+(': passed' if expected == 0 else ': compiled and detected'), flush=True)
        print(tested.stdout.splitlines()[-1], flush=True)
