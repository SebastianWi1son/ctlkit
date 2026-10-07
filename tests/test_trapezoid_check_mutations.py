"""Validate input-check defects, standalone headers and rejected math modes."""

import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
CHECK = ROOT / "planning/models/trapezoid/solver/check"
CONFIGURATION = CHECK / "configuration.cpp"
INPUT = CHECK / "input.cpp"
MUTATIONS = (
    ("rate finite", CONFIGURATION, "!predicates::is_finite(constraints.max_rate_)", "false"),
    ("accel finite", CONFIGURATION, "!predicates::is_finite(constraints.max_accel_)", "false"),
    ("rate positive", CONFIGURATION, "constraints.max_rate_ <= 0.0f", "false"),
    ("accel positive", CONFIGURATION, "constraints.max_accel_ <= 0.0f", "false"),
    ("rate zero", CONFIGURATION, "constraints.max_rate_ <= 0.0f", "constraints.max_rate_ < 0.0f"),
    ("accel zero", CONFIGURATION, "constraints.max_accel_ <= 0.0f", "constraints.max_accel_ < 0.0f"),
    ("configuration error", CONFIGURATION, "return SolverError::invalid_constraints;", "return SolverError::none;"),
    ("value finite", INPUT, "!predicates::is_finite(value)", "(static_cast<void>(value), false)"),
    ("initial rate finite", INPUT, "!predicates::is_finite(rate)", "false"),
    ("initial rate limit", INPUT, "std::fabs(rate) > constraints.max_rate_", "(static_cast<void>(constraints), false)"),
    ("inclusive rate limit", INPUT, "std::fabs(rate) > constraints.max_rate_", "std::fabs(rate) >= constraints.max_rate_"),
    ("negative rate limit", INPUT, "std::fabs(rate) > constraints.max_rate_", "rate > constraints.max_rate_"),
    ("initial error", INPUT, "return SolverError::invalid_initial_state;", "return SolverError::invalid_target;"),
    ("target finite", INPUT, "!predicates::is_finite(target)", "(static_cast<void>(target), false)"),
    ("dt finite", INPUT, "!predicates::is_finite(dt)", "false"),
    ("dt positive", INPUT, "dt <= 0.0f", "false"),
    ("dt zero", INPUT, "dt <= 0.0f", "dt < 0.0f"),
)


def run(command, **kwargs):
    return subprocess.run(list(map(str, command)), capture_output=True, text=True, **kwargs)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cxx", default="g++")
    args = parser.parse_args()
    flags = [args.cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", ROOT, "-I", CHECK]
    sources = {path: path.read_text() for path in (CONFIGURATION, INPUT)}
    for name, path, before, _ in MUTATIONS:
        if sources[path].count(before) != 1:
            raise RuntimeError(f"Stale mutation anchor: {name}")

    for header in (CHECK / "configuration.hpp", CHECK / "input.hpp", CHECK.parent / "contracts/error.hpp"):
        source = f'#include <{header.relative_to(ROOT)}>\n'
        compiled = run(flags + ["-fsyntax-only", "-x", "c++", "-"], input=source)
        if compiled.returncode:
            raise RuntimeError(f"Standalone header failed: {header}\n{compiled.stderr}")
        print(f"{header.name}: standalone header passed", flush=True)

    with tempfile.TemporaryDirectory(prefix="ctlkit_trapezoid_check_mutations_") as temporary:
        directory = Path(temporary)
        executable = directory / "probe"

        def verify(name, units, broken):
            compiled = run(flags + units + [ROOT / "tests/trapezoid_checks_test.cpp", "-o", executable])
            if compiled.returncode:
                raise RuntimeError(f"{name}: compilation failed, not detection\n{compiled.stderr}")
            result = run([executable])
            expected = 1 if broken else 0
            if result.returncode != expected:
                raise RuntimeError(f"{name}: exit {result.returncode}, wanted {expected}\n{result.stdout}{result.stderr}")
            print(name + (": detected" if broken else ": passed"), flush=True)

        verify("baseline", list(sources), False)
        for name, path, before, after in MUTATIONS:
            changed = directory / "mutated.cpp"
            changed.write_text(sources[path].replace(before, after))
            verify(name, [changed if unit == path else unit for unit in sources], True)

        # Compile each translation unit independently: another file's guard
        # must not hide a missing guard in the file under test.
        for path in sources:
            for mode in ("-ffast-math", "-ffinite-math-only"):
                compiled = run(flags + [mode, "-c", path, "-o", directory / "mode.o"])
                if compiled.returncode == 0 or "Trapezoid checks require finite-value checks" not in compiled.stderr:
                    raise RuntimeError(f"{path.name}: {mode} was not rejected by the guard\n{compiled.stderr}")
                print(f"{path.name}: {mode} rejected", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
