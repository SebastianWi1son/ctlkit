"""Compile every check defect and require runtime rejection by independent tests."""

import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def verify_suite(name, sources, tests, headers, mutations, guards, diagnostic, arguments=()):
    parser = argparse.ArgumentParser()
    parser.add_argument('--cxx', default='g++')
    args = parser.parse_args()
    units = [ROOT / source for source in sources if source.endswith('.cpp')]
    originals = {source: (ROOT / source).read_text() for source in sources}
    flags = [args.cxx, '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
             '-I', str(ROOT)]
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
            result = run([executable, *arguments])
            if result.returncode != (1 if broken else 0):
                raise RuntimeError(f'{label}: unexpected exit {result.returncode}\n{result.stdout}{result.stderr}')
            print(f'{label}: ' + ('detected' if broken else 'passed'), flush=True)

        check('baseline', units, False)
        for label, source, before, after in mutations:
            if originals[source].count(before) != 1:
                raise RuntimeError(f'{label}: stale or ambiguous mutation anchor')
            # Shadow a header at its real include path so every caller sees the
            # defect; compiling a header as a separate unit would miss it.
            changed = directory / source if source.endswith('.hpp') else directory / Path(source).name
            changed.parent.mkdir(parents=True, exist_ok=True)
            changed.write_text(originals[source].replace(before, after, 1))
            previous_flags = flags[:]
            flags[1:1] = ['-I', str(directory)]
            check(label, [changed if str(unit.relative_to(ROOT)) == source else unit for unit in units], True)
            flags[:] = previous_flags
            changed.unlink()
        for source in guards:
            for mode in ('-ffast-math', '-ffinite-math-only'):
                if source.endswith('.hpp'):
                    result = run(flags + [mode, '-fsyntax-only', '-x', 'c++', '-'],
                                 input=f'#include <{source}>\n')
                else:
                    result = run(flags + [mode, '-c', ROOT / source, '-o', directory / 'mode.o'])
                if result.returncode == 0 or diagnostic not in result.stderr:
                    raise RuntimeError(f'{source}: {mode} not explicitly rejected\n{result.stderr}')
        print(f'{len(mutations)} compiled defects detected; headers and math guards passed', flush=True)


def verify_guard_faults(cxx, name, fixture, faults):
    """Prove output guards that no finite input reaches.

    Each fault is (label, {header: (anchor, replacement)}, guard_header, (guard, disabled)). The
    prescribed fault is shadowed at the header's real include path; the fixture must see it
    rejected, and again with the guard rewritten to disabled it must see the defect (exit 1).
    """
    with tempfile.TemporaryDirectory(prefix=f'ctlkit_{name}_faults_') as temporary:
        directory = Path(temporary)
        for label, shadows, guard_header, (guard, disabled) in faults:
            texts = {header: (ROOT / header).read_text() for header in {*shadows, guard_header}}
            for header, (anchor, _) in shadows.items():
                if texts[header].count(anchor) != 1:
                    raise RuntimeError(f'{label}: stale fault anchor in {header}')
            if texts[guard_header].count(guard) != 1:
                raise RuntimeError(f'{label}: stale guard anchor')
            for broken in (False, True):
                for header, text in texts.items():
                    if header in shadows:
                        anchor, replacement = shadows[header]
                        text = '#include <limits>\n' + text.replace(anchor, replacement)
                    if broken and header == guard_header:
                        text = text.replace(guard, disabled)
                    shadow = directory / header
                    shadow.parent.mkdir(parents=True, exist_ok=True)
                    shadow.write_text(text)
                executable = directory / 'probe'
                compiled = subprocess.run([cxx, '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                    '-I', str(directory), '-I', str(ROOT), str(ROOT / fixture), '-o', str(executable)],
                    capture_output=True, text=True)
                if compiled.returncode:
                    raise RuntimeError(f'{label}: compile failure is not detection\n{compiled.stderr}')
                result = subprocess.run([executable], capture_output=True, text=True)
                if result.returncode != (1 if broken else 0):
                    raise RuntimeError(f'{label}: unexpected exit {result.returncode}\n{result.stdout}{result.stderr}')
            for header in texts:
                (directory / header).unlink()
            print(f'{label}: prescribed fault rejected; guard defect detected', flush=True)
