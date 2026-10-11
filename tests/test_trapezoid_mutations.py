"""Compile single-line planner defects; compilation failure is not detection."""

import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
CORE = ROOT / "planning/trapezoid/core/trapezoid.cpp"
HELPERS = ROOT / "planning/trapezoid/core/plan/profile_construction.cpp"
PHASE = ROOT / "planning/trapezoid/core/evaluate/phase_reference.cpp"
NUMERICS = ROOT / "planning/trapezoid/core/math/numerics.hpp"
CHECK = ROOT / "planning/trapezoid/solver/check/braking_span.hpp"
PLANNER = ROOT / "planning/trapezoid/solver/solve/target_decision.hpp"
MUTATIONS = (
    ("braking uses rate limit", HELPERS, "duration_brake = rate_peak / accel_max;",
     "duration_brake = rate_peak / rate_max;", "golden"),
    ("stationary ignores initial rate", CORE, "span_target == 0.0f && start_rate == 0.0f",
     "span_target == 0.0f && start == 0.0f", "state"),
    ("direction ignores stopping point", HELPERS, "residual_stop >= 0.0f ? 1.0f : -1.0f",
     "value_target >= value_start ? 1.0f : -1.0f", "golden"),
    ("crossing loses signed rate", HELPERS, "rate_initial * direction", "std::fabs(rate_initial)", "golden"),
    ("bypass rejects equality", CHECK, "direction * residual_stop < 0.0f", "direction * residual_stop <= 0.0f", "state"),
    ("bypass rejects targets behind", CHECK, "direction * (request - start) >= 0.0f",
     "(static_cast<void>(request - start), true)", "state"),
    ("policy reversed", PLANNER, "policy == BrakingPolicy::bypass", "policy == BrakingPolicy::cross_and_return", "state"),
    ("bypass loses exact stopping boundary", CHECK,
     "detail::calculate_stop_residual(start, request,\n        start_rate, constraints.max_accel_)",
     "constraints.max_accel_ * ((request - start) - start_rate * std::fabs(start_rate) / (2.0f * constraints.max_accel_))",
     "state"),
    ("residual span tail sign", NUMERICS, "+ (start_virtual - value_start)",
     "- (start_virtual - value_start)", "residual"),
    ("residual half rate", NUMERICS, "0.5f * rate_initial", "rate_initial", "residual"),
    ("residual signed magnitude", NUMERICS, "-half_rate, std::fabs(rate_initial)", "-half_rate, rate_initial", "residual"),
    ("residual product tail lost", NUMERICS, "std::fma(first, second, -product_hi)",
     "0.0f * std::fma(first, second, -product_hi)", "residual"),
    ("residual fused product lost", NUMERICS, "std::fma(first, second, -product_hi)",
     "first * second - product_hi", "residual"),
    ("residual span tail lost", NUMERICS, "accel_max, span_lo)", "accel_max, 0.0f * span_lo)", "residual"),
    ("residual expansion error lost", NUMERICS, "(sum - sum_virtual) + (terms[i] - term_virtual)",
     "0.0f * ((sum - sum_virtual) + (terms[i] - term_virtual))", "residual"),
    ("residual stop sign", NUMERICS, "-half_rate, std::fabs(rate_initial)", "half_rate, std::fabs(rate_initial)", "residual"),
    ("planner discards residual repair", CORE, "detail::calculate_plan(start, target, start_rate, constrains)",
     "detail::calculate_plan(start, target, 0.0f * start_rate, constrains)", "golden"),
    ("first reference loses initial state", CORE, "elapsed == 0.0f ? phase.phase_start_",
     "elapsed == 0.0f ? ReferenceState{}", "residual"),
    ("zero durations alter initial state", HELPERS, "previous.duration_ == 0.0f ? previous.phase_start_",
     "previous.duration_ == 0.0f ? ReferenceState{}", "residual"),
    ("triangle loses return peak", HELPERS, "std::sqrt(rate_peak_square)",
     "0.0f * std::sqrt(rate_peak_square)", "golden"),
    ("cruise division replaced", HELPERS, "(cruise_square_actual / rate_peak) / accel_max",
     "(cruise_square_actual * rate_peak) / accel_max", "golden"),
)



def run(command):
    return subprocess.run(list(map(str, command)), capture_output=True, text=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cxx", default="g++")
    parser.add_argument("--build-dir", type=Path, default=ROOT / "build")
    args = parser.parse_args()
    sources = {path: path.read_text() for path in (CORE, HELPERS, PHASE, CHECK, PLANNER, NUMERICS)}
    for name, path, before, _, _ in MUTATIONS:
        if sources[path].count(before) != 1:
            raise RuntimeError(f"Stale mutation anchor: {name}")
    fixtures = sorted((ROOT / "tests/golden").glob("trapezoid_*.csv"))
    if not fixtures:
        raise RuntimeError("No committed trapezoid fixtures")
    flags = [args.cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror"]
    flags += ["-I", ROOT]
    for directory in dict.fromkeys(path.parent for path in sources):
        flags += ["-I", directory]
    with tempfile.TemporaryDirectory(prefix="ctlkit_trapezoid_mutations_") as temporary:
        directory = Path(temporary)

        def verify(name, units, suite, broken):
            units = [unit for unit in units if unit.suffix == ".cpp"]
            executable = directory / "probe"
            command = flags[:1] + ["-I", directory] + flags[1:] + units
            if suite == "state":
                command += [ROOT / "tests/trapezoid_state_test.cpp", ROOT / "tests/trapezoid_header_probe.cpp"]
                inputs = []
            elif suite == "residual":
                command += [ROOT / "tests/trapezoid_stop_residual_test.cpp"]
                inputs = []
            else:
                command += [ROOT / "tests/golden_test.cpp",
                            args.build_dir / "pid/libctl_pid.a"]
                inputs = fixtures
            compiled = run(command + ["-o", executable])
            if compiled.returncode:
                raise RuntimeError(f"{name}: compilation failed\n{compiled.stdout}{compiled.stderr}")
            result = run([executable, *inputs])
            expected = 1 if broken else 0
            if result.returncode != expected:
                raise RuntimeError(f"{name}: exit {result.returncode}, wanted {expected}\n{result.stdout}{result.stderr}")
            print(name + (": detected" if broken else ": passed"), flush=True)

        for suite in ("state", "golden", "residual"):
            verify("baseline " + suite, list(sources), suite, False)
        for name, path, before, after, suite in MUTATIONS:
            changed = directory / path.relative_to(ROOT) if path.suffix == ".hpp" else directory / "mutated.cpp"
            changed.parent.mkdir(parents=True, exist_ok=True)
            changed.write_text(sources[path].replace(before, after))
            verify(name, [changed if unit == path else unit for unit in sources], suite, True)
            changed.unlink()
        for mode in ("-ffast-math", "-ffinite-math-only"):
            result = run(flags + [mode, "-c", HELPERS, "-o", directory / "mode.o"])
            if result.returncode == 0 or "Trapezoid residual requires strict floating-point arithmetic" not in result.stderr:
                raise RuntimeError(f"Residual arithmetic: {mode} not explicitly rejected\n{result.stderr}")
        print("Residual math guards: passed", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
