"""Compile single-line planner defects; compilation failure is not detection."""

import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
CORE = ROOT / "planning/models/trapezoid/planner/planner.cpp"
HELPERS = ROOT / "planning/models/trapezoid/planner/plan/profile_construction.cpp"
PHASE = ROOT / "planning/models/trapezoid/planner/evaluate/phase_reference.cpp"
CHECK = ROOT / "planning/models/trapezoid/solver/check/braking_span.cpp"
PLANNER = ROOT / "planning/models/trapezoid/solver/solve/target_decision.cpp"
MUTATIONS = (
    ("braking uses rate limit", HELPERS,
     "math::RateChange{std::fabs(start_rate), 0.0f}, -max_accel)",
     "math::RateChange{std::fabs(start_rate), 0.0f}, -max_rate)", "golden"),
    ("stationary ignores initial rate", CORE, "span_target == 0.0f && start_rate == 0.0f",
     "span_target == 0.0f && start == 0.0f", "state"),
    ("direction ignores stopping point", HELPERS, "span_target >= span_stop", "span_target >= 0.0f * span_stop", "golden"),
    ("crossing loses signed span", CORE, "span_target * direction, start_rate * direction",
     "((span_target < 0.0f) ? -span_target : span_target), start_rate * direction", "golden"),
    ("bypass rejects equality", CHECK, "span_remaining < span_brake", "span_remaining <= span_brake", "state"),
    ("bypass rejects targets behind", CHECK, "span_remaining >= 0.0f && span_remaining < span_brake",
     "span_remaining < span_brake", "state"),
    ("policy reversed", PLANNER, "policy == BrakingPolicy::bypass", "policy == BrakingPolicy::cross_and_return", "state"),
)


def run(command):
    return subprocess.run(list(map(str, command)), capture_output=True, text=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cxx", default="g++")
    parser.add_argument("--build-dir", type=Path, default=ROOT / "build")
    args = parser.parse_args()
    sources = {path: path.read_text() for path in (CORE, HELPERS, PHASE, CHECK, PLANNER)}
    for name, path, before, _, _ in MUTATIONS:
        if sources[path].count(before) != 1:
            raise RuntimeError(f"Stale mutation anchor: {name}")
    fixtures = sorted((ROOT / "tests/golden").glob("trapezoid_*.csv"))
    if not fixtures:
        raise RuntimeError("No committed trapezoid fixtures")
    flags = [args.cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror"]
    for module in ("signal", "pid"):
        flags += ["-I", ROOT / module / "inc"]
    flags += ["-I", ROOT]
    for directory in dict.fromkeys(path.parent for path in sources):
        flags += ["-I", directory]
    with tempfile.TemporaryDirectory(prefix="ctlkit_trapezoid_mutations_") as temporary:
        directory = Path(temporary)

        def verify(name, units, suite, broken):
            executable = directory / "probe"
            command = flags + units
            if suite == "state":
                command += [ROOT / "tests/trapezoid_state_test.cpp", ROOT / "tests/trapezoid_header_probe.cpp"]
                inputs = []
            else:
                command += [ROOT / "tests/golden_test.cpp", ROOT / "planning/models/smooth_planner/core/smooth_planner.cpp",
                            args.build_dir / "pid/libctl_pid.a", args.build_dir / "signal/libctl_signal.a"]
                inputs = fixtures
            compiled = run(command + ["-o", executable])
            if compiled.returncode:
                raise RuntimeError(f"{name}: compilation failed\n{compiled.stdout}{compiled.stderr}")
            result = run([executable, *inputs])
            expected = 1 if broken else 0
            if result.returncode != expected:
                raise RuntimeError(f"{name}: exit {result.returncode}, wanted {expected}\n{result.stdout}{result.stderr}")
            print(name + (": detected" if broken else ": passed"), flush=True)

        for suite in ("state", "golden"):
            verify("baseline " + suite, list(sources), suite, False)
        for name, path, before, after, suite in MUTATIONS:
            changed = directory / "mutated.cpp"
            changed.write_text(sources[path].replace(before, after))
            verify(name, [changed if unit == path else unit for unit in sources], suite, True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
