"""Compile every check defect and require runtime rejection by independent tests."""

import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def verify_suite(name, sources, tests, headers, mutations, guards, diagnostic):
    parser = argparse.ArgumentParser()
    parser.add_argument('--cxx', default='g++')
    args = parser.parse_args()
    units = [ROOT / source for source in sources]
    originals = {source: (ROOT / source).read_text() for source in sources}
    flags = [args.cxx, '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
             '-I', str(ROOT), '-I', str(ROOT / 'signal/inc')]
    for directory in sorted({str(unit.parent) for unit in units}):
        flags += ['-I', directory]

    def run(command, **kwargs):
        return subprocess.run(list(map(str, command)), capture_output=True, text=True, **kwargs)

    for header in headers:
        result = run(flags + ['-fsyntax-only', '-x', 'c++', '-'],
                     input=f'#include <{header}>\n')
        if result.returncode:
            raise RuntimeError(f'{header}: standalone inclusion failed\n{result.stderr}')
    with tempfile.TemporaryDirectory(prefix=f'ctlkit_{name}_mutations_') as temporary:
        directory = Path(temporary)
        executable = directory / 'probe'

        def check(label, inputs, broken):
            result = run(flags + inputs + [ROOT / test for test in tests] + ['-o', executable])
            if result.returncode:
                raise RuntimeError(f'{label}: compile failure is not detection\n{result.stderr}')
            result = run([executable])
            if result.returncode != (1 if broken else 0):
                raise RuntimeError(f'{label}: unexpected exit {result.returncode}\n{result.stdout}{result.stderr}')
            print(f'{label}: ' + ('detected' if broken else 'passed'), flush=True)

        check('baseline', units, False)
        for label, source, before, after in mutations:
            if originals[source].count(before) != 1:
                raise RuntimeError(f'{label}: stale or ambiguous mutation anchor')
            changed = directory / Path(source).name
            changed.write_text(originals[source].replace(before, after, 1))
            check(label, [changed if str(unit.relative_to(ROOT)) == source else unit for unit in units], True)
        for source in guards:
            for mode in ('-ffast-math', '-ffinite-math-only'):
                result = run(flags + [mode, '-c', ROOT / source, '-o', directory / 'mode.o'])
                if result.returncode == 0 or diagnostic not in result.stderr:
                    raise RuntimeError(f'{source}: {mode} not explicitly rejected\n{result.stderr}')
        print(f'{len(mutations)} compiled defects detected; headers and math guards passed', flush=True)
