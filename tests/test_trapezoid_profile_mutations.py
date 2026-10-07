"""Compile profile-check defects; only runtime rejection counts as detection."""

import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
CHECK = ROOT / "planning/models/trapezoid/solver/check"
SOURCE = CHECK / "profile.cpp"
MUTATIONS = (
    ("target finite", "!predicates::is_finite(profile.target_)", "false"),
    ("phase value finite", "!predicates::is_finite(start.value_)", "false"),
    ("phase rate finite", "!predicates::is_finite(start.rate_)", "false"),
    ("phase accel finite", "!predicates::is_finite(start.accel_)", "false"),
    ("negative phase duration", "phase.duration_ < 0.0f", "false"),
    ("zero phase duration", "phase.duration_ < 0.0f", "phase.duration_ <= 0.0f"),
    ("zero total duration", "profile.duration_ < 0.0f", "profile.duration_ <= 0.0f"),
    ("duration accumulation", "duration_sum += phase.duration_;", "duration_sum = phase.duration_;"),
    ("duration addition order", "duration_sum += phase.duration_;",
     "duration_sum = (profile.phase_[1].duration_ + profile.phase_[2].duration_) + profile.phase_[0].duration_;"),
    ("duration mismatch", "duration_sum != profile.duration_", "duration_sum == profile.duration_"),
    ("phase selection", "const auto &start = phase.phase_start_;", "const auto &start = profile.phase_[0].phase_start_;"),
    ("first error", "return SolverError::numerical_failure;", "return SolverError::invalid_target;"),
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
        if (name == "first error" and count < 1) or (name != "first error" and count != 1):
            raise RuntimeError(f"Stale mutation anchor: {name}")

    header = '#include <planning/models/trapezoid/solver/check/profile.hpp>\n'
    compiled = run(flags + ["-fsyntax-only", "-x", "c++", "-"], input=header)
    if compiled.returncode:
        raise RuntimeError(f"Standalone profile header failed\n{compiled.stderr}")
    print("profile.hpp: standalone header passed", flush=True)

    with tempfile.TemporaryDirectory(prefix="ctlkit_trapezoid_profile_mutations_") as temporary:
        directory = Path(temporary)
        executable = directory / "probe"

        def verify(name, unit, broken):
            compiled = run(flags + [unit, ROOT / "tests/trapezoid_profile_test.cpp", "-o", executable])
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
            changed.write_text(source.replace(before, after, 1))
            verify(name, changed, True)

        for mode in ("-ffast-math", "-ffinite-math-only"):
            compiled = run(flags + [mode, "-c", SOURCE, "-o", directory / "mode.o"])
            if compiled.returncode == 0 or "Trapezoid checks require finite-value checks" not in compiled.stderr:
                raise RuntimeError(f"{mode} was not rejected by the guard\n{compiled.stderr}")
            print(f"profile.cpp: {mode} rejected", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
