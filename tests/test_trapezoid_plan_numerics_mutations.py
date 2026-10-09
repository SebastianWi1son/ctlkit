"""Validate planning-base defects, standalone header and rejected math modes."""

import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
CHECK = ROOT / "planning/trapezoid/solver/check"
SOURCE = CHECK / "plan_numerics.hpp"
MUTATIONS = (
    ("target span finite", "!std::isfinite(span_target)", "false"),
    ("stationary path", "span_target == 0.0f && rate_initial == 0.0f", "false"),
    ("moving same target", "span_target == 0.0f && rate_initial == 0.0f", "span_target == 0.0f"),
    ("initial square", "rate_initial * rate_initial", "0.0f * rate_initial"),
    ("maximum square", "constraints.max_rate_ * constraints.max_rate_", "constraints.max_rate_"),
    ("twice acceleration", "2.0f * constraints.max_accel_", "constraints.max_accel_"),
    ("initial brake division", "rate_initial_square / accel_twice", "rate_initial_square * accel_twice"),
    ("maximum brake division", "rate_max_square / accel_twice", "rate_max_square * accel_twice"),
    ("initial brake underflow", "rate_initial != 0.0f && span_initial_brake == 0.0f", "false"),
    ("zero initial rate", "rate_initial != 0.0f && span_initial_brake == 0.0f", "span_initial_brake == 0.0f"),
    ("maximum brake underflow", "span_max_brake <= 0.0f", "span_max_brake < 0.0f"),
    ("accel span subtraction", "rate_max_square - rate_initial_square", "rate_max_square + rate_initial_square"),
    ("full-rate sum finite", "!std::isfinite(span_full_rate)", "std::isnan(span_full_rate)"),
    ("error category", "return SolverError::numerical_failure;", "return SolverError::invalid_target;"),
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
        count = source.count(before)
        if (name == "error category" and count < 1) or (name != "error category" and count != 1):
            raise RuntimeError(f"Stale mutation anchor: {name}")

    header = '#include <planning/trapezoid/solver/check/plan_numerics.hpp>\n'
    compiled = run(flags + ["-fsyntax-only", "-x", "c++", "-"], input=header)
    if compiled.returncode:
        raise RuntimeError(f"Standalone plan_numerics header failed\n{compiled.stderr}")
    print("plan_numerics.hpp: standalone header passed", flush=True)

    with tempfile.TemporaryDirectory(prefix="ctlkit_trapezoid_plan_numerics_mutations_") as temporary:
        directory = Path(temporary)
        executable = directory / "probe"

        def verify(name, broken):
            compiled = run(flags[:1] + ["-I", directory] + flags[1:]
                + [ROOT / "tests/trapezoid_plan_numerics_test.cpp", "-o", executable])
            if compiled.returncode:
                raise RuntimeError(f"{name}: compilation failed, not detection\n{compiled.stderr}")
            result = run([executable])
            expected = 1 if broken else 0
            if result.returncode != expected:
                raise RuntimeError(f"{name}: exit {result.returncode}, wanted {expected}\n{result.stdout}{result.stderr}")
            print(name + (": detected" if broken else ": passed"), flush=True)

        verify("baseline", False)
        for name, before, after in MUTATIONS:
            changed = directory / SOURCE.relative_to(ROOT)
            changed.parent.mkdir(parents=True, exist_ok=True)
            changed.write_text(source.replace(before, after, 1))
            verify(name, True)
            changed.unlink()

        for mode in ("-ffast-math", "-ffinite-math-only"):
            compiled = run(flags + [mode, "-fsyntax-only", "-x", "c++", "-"], input=header)
            if compiled.returncode == 0 or "Trapezoid checks require finite-value checks" not in compiled.stderr:
                raise RuntimeError(f"{mode} was not rejected by the guard\n{compiled.stderr}")
            print(f"plan_numerics.hpp: {mode} rejected", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
