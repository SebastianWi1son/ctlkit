"""Independent shared predicate classification and unsafe-math rejection."""
import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
HEADER = ROOT / 'common/numeric_predicates.hpp'
MUTATIONS = [
    ('infinity accepted', '!std::isnan(value)'),
    ('sign policy injected', 'std::isfinite(value) && value > 0.0f'),
    ('zero policy injected', 'std::isfinite(value) && value != 0.0f'),
    ('subnormal rejected', 'std::isfinite(value) && std::fabs(value) >= 0x1p-126f'),
    ('nonfinite union', 'std::isfinite(value) || std::isinf(value)'),
]

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cxx', default='g++')
    args = parser.parse_args()
    original = HEADER.read_text()
    anchor = 'return std::isfinite(value);'
    if original.count(anchor) != 1:
        raise RuntimeError('Stale predicate mutation anchor')
    with tempfile.TemporaryDirectory(prefix='ctlkit_numeric_predicate_mutations_') as temporary:
        directory = Path(temporary)
        (directory / 'common').mkdir()
        changed = directory / 'common/numeric_predicates.hpp'
        flags = [args.cxx, '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                 '-I', str(directory), '-I', str(ROOT)]
        def run(command, **kwargs):
            return subprocess.run(list(map(str, command)), capture_output=True, text=True, **kwargs)
        for name, expression in [('baseline', None)] + MUTATIONS:
            changed.write_text(original if expression is None else original.replace(anchor, f'return {expression};'))
            executable = directory / 'probe'
            compiled = run(flags + [ROOT / 'tests/numeric_predicates_test.cpp', '-o', executable])
            if compiled.returncode:
                raise RuntimeError(f'{name}: compile failure is not detection\n{compiled.stderr}')
            result = run([executable])
            if result.returncode != (0 if expression is None else 1):
                raise RuntimeError(f'{name}: unexpected exit {result.returncode}\n{result.stdout}{result.stderr}')
            print(name + (': passed' if expression is None else ': detected'), flush=True)
        changed.write_text(original)
        for mode in ('-ffast-math', '-ffinite-math-only'):
            result = run(flags + [mode, '-fsyntax-only', '-x', 'c++', '-'],
                         input='#include <common/numeric_predicates.hpp>\n')
            if result.returncode == 0 or 'ctlkit predicates require finite-value checks' not in result.stderr:
                raise RuntimeError(f'{mode}: predicate guard missing\n{result.stderr}')
            print(mode + ': rejected', flush=True)
    return 0

if __name__ == '__main__':
    raise SystemExit(main())
