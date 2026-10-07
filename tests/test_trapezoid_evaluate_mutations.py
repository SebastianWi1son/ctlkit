"""Validate elapsed/reference defects, standalone header and rejected math modes."""

import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
CHECK = ROOT / "planning/models/trapezoid/solver/check"
SOURCE = CHECK / "evaluate.cpp"
MUTATIONS = (
    ("elapsed finite", "!predicates::is_finite(elapsed)", "false"),
    ("negative elapsed", "elapsed < 0.0f", "false"),
    ("zero elapsed", "elapsed < 0.0f", "elapsed <= 0.0f"),
    ("elapsed error",
     "if (!predicates::is_finite(elapsed) || elapsed < 0.0f) {\n        return SolverError::numerical_failure;",
     "if (!predicates::is_finite(elapsed) || elapsed < 0.0f) {\n        return SolverError::invalid_dt;"),
    ("reference value finite", "!predicates::is_finite(reference.value_)", "false"),
    ("reference rate finite", "!predicates::is_finite(reference.rate_)", "false"),
    ("reference accel finite", "!predicates::is_finite(reference.accel_)", "false"),
    ("reference error",
     "|| !predicates::is_finite(reference.accel_)) {\n        return SolverError::numerical_failure;",
     "|| !predicates::is_finite(reference.accel_)) {\n        return SolverError::invalid_initial_state;"),
)


def run(command, **kwargs):
    return subprocess.run(list(map(str, command)), capture_output=True, text=True, **kwargs)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cxx", default="g++")
    args = parser.parse_args()
    flags = [args.cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", ROOT, "-I", CHECK]
    source = SOURCE.read_text()
    for name, before, _ in MUTATIONS:
        if source.count(before) != 1:
            raise RuntimeError(f"Stale mutation anchor: {name}")

    header = '#include <planning/models/trapezoid/solver/check/evaluate.hpp>\n'
    compiled = run(flags + ["-fsyntax-only", "-x", "c++", "-"], input=header)
    if compiled.returncode:
        raise RuntimeError(f"Standalone evaluate header failed\n{compiled.stderr}")
    print("evaluate.hpp: standalone header passed", flush=True)

    with tempfile.TemporaryDirectory(prefix="ctlkit_trapezoid_evaluate_mutations_") as temporary:
        directory = Path(temporary)
        executable = directory / "probe"

        def verify(name, unit, broken):
            compiled = run(flags + [unit, ROOT / "tests/trapezoid_evaluate_test.cpp", "-o", executable])
            if compiled.returncode:
                raise RuntimeError(f"{name}: compilation failed, not detection\n{compiled.stderr}")
            result = run([executable])
            expected = 1 if broken else 0
            if result.returncode != expected:
                raise RuntimeError(f"{name}: exit {result.returncode}, wanted {expected}\n{result.stdout}{result.stderr}")
            print(name + (": detected" if broken else ": passed"), flush=True)

        verify("baseline", SOURCE, False)
        for name, before, after in MUTATIONS:
            changed = directory / "mutated.cpp"
            changed.write_text(source.replace(before, after))
            verify(name, changed, True)

        for mode in ("-ffast-math", "-ffinite-math-only"):
            compiled = run(flags + [mode, "-c", SOURCE, "-o", directory / "mode.o"])
            if compiled.returncode == 0 or "Trapezoid checks require finite-value checks" not in compiled.stderr:
                raise RuntimeError(f"{mode} was not rejected by the guard\n{compiled.stderr}")
            print(f"evaluate.cpp: {mode} rejected", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
