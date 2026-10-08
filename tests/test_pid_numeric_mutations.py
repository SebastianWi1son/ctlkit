#!/usr/bin/env python3
"""Compile real one-line defects in temporary sources; each must fail a property.

The test never alters the working source or derives numerical expectations from it.
Fast-math flags must fail compilation with the documented guard diagnostic.
"""
import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SOURCES = [ROOT / name for name in (
    "pid/solver/pid.cpp", "pid/core/terms.cpp", "pid/core/math.cpp",
    "pid/solver/check/configuration.cpp",
)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cxx", required=True)
    args = parser.parse_args()
    # Reassemble moved definitions only for the existing mutation harness.
    # CMake regressions independently compile the actual separate units.
    source = "\n".join(path.read_text() for path in SOURCES)
    mutants = {
        "constructor fault": ("input_fault_ = !config_valid();", "input_fault_ = false;", 1),
        "calc configuration": ("!config_valid() || !is_finite(cmd)", "!is_finite(cmd)", 1),
        "reset configuration fault": ("// Reset cannot repair immutable invalid configuration.\n    input_fault_ = !config_valid();", "// Reset cannot repair immutable invalid configuration.\n    input_fault_ = false;", 1),
        "negative Tf": (" && t.d_filter_Tf_ >= 0.0f", "", 1),
        "integral injection": ("!config_valid() || !is_finite(x)", "false", 1),
        "gain group injection": ("if (!gains_valid(g))", "if (false)", 1),
        "initialization configuration": ("!config_valid() || !finite", "!finite", 1),
        "P clamp masks overflow": ("cfg_.gains_.kp_ * error;", "constrainf(cfg_.gains_.kp_ * error, cfg_.limits_.out_range_);", 1),
        "D difference clamp": ("measure - measure_prev_;", "constrainf(measure - measure_prev_, LimitRange{true, -3.402823466e+38f, 3.402823466e+38f});", 1),
        "D factor clamp": ("-cfg_.gains_.kd_ * (1.0f / dt);", "constrainf(-cfg_.gains_.kd_ * (1.0f / dt), LimitRange{true, -3.402823466e+38f, 3.402823466e+38f});", 1),
        "D raw clamp": ("if (!is_finite(raw))", "raw = constrainf(raw, cfg_.limits_.out_range_); if (!is_finite(raw))", 1),
        "integral candidates": ("!is_finite(error_sum) || !is_finite(delta_i) || !is_finite(candidate)", "false", 1),
        "conditional baseline": ("if (!is_finite(base_output))", "if (false)", 1),
        "P/D clamp masks overflow": ("p_term + d_term;", "constrainf(p_term + d_term, cfg_.limits_.out_range_);", 1),
        "output request before clamp": ("if (!is_finite(requested))", "if (false)", 1),
        "ramp boundaries": ("!is_finite(step) || !is_finite(last_output_ + step)\n            || !is_finite(last_output_ - step)", "step < 0.0f", 1),
        "filter partial write": ("next_filter, d_term)", "d_filter_, d_term)", 1),
        "integral fault accepted": (
            "if (!is_finite(error_sum) || !is_finite(delta_i) || !is_finite(candidate)) {\n        return false;",
            "if (!is_finite(error_sum) || !is_finite(delta_i) || !is_finite(candidate)) {\n        return true;", 1),
        "reject error history reset": (
            "float PID::reject_tick() {\n    input_fault_ = true;",
            "float PID::reject_tick() {\n    input_fault_ = true; error_prev_ = 0.0f;", 1),
        "reject measurement history reset": (
            "float PID::reject_tick() {\n    input_fault_ = true;",
            "float PID::reject_tick() {\n    input_fault_ = true; measure_prev_ = 0.0f;", 1),
        "reject status reset": (
            "float PID::reject_tick() {\n    input_fault_ = true;",
            "float PID::reject_tick() {\n    input_fault_ = true; status_ = Status();", 1),
        "reject fault omitted": (
            "float PID::reject_tick() {\n    input_fault_ = true;",
            "float PID::reject_tick() {\n    input_fault_ = false;", 1),
        "reject output changed": (
            "float PID::reject_tick() {\n    input_fault_ = true;\n    return last_output_;",
            "float PID::reject_tick() {\n    input_fault_ = true;\n    return 0.0f;", 1),
        "early dt status write": ("if (next_status.dt_rejected_) { dt = 0.001f; }", "if (next_status.dt_rejected_) { dt = 0.001f; status_ = next_status; }", 1),
        "disabled ramp bypass": ("output = limited;", "output = ramp.calc(limited, dt);", 1),
    }
    # Each configuration component has its own rejection witness.
    for term in ("g.kp_", "g.ki_", "g.kd_",
                 "t.thresh_i_sep_", "t.max_rate_out_", "t.d_filter_Tf_"):
        mutants["configuration " + term] = (f"is_finite({term})", "true", 1)

    mutants.update({
        "disabled range clamps": ("if (!range.enabled_) { return val; }", "/* always clamp */", 1),
        "output interval validation": ("range_valid(l.out_range_)", "true", 1),
        "integral interval validation": ("range_valid(l.i_range_)", "true", 1),
        "lower endpoint finite": ("!is_finite(range.lower_)", "false", 1),
        "upper endpoint finite": ("!is_finite(range.upper_)", "false", 1),
        "zero below range": ("range.lower_ <= 0.0f", "true", 1),
        "zero above range": ("range.upper_ >= 0.0f", "true", 1),
        "integral injection interval": ("integral_ = constrainf(x, cfg_.limits_.i_range_);", "integral_ = x;", 1),
        "initialize integral interval": ("constrainf(initial.integral_, cfg_.limits_.i_range_)", "initial.integral_", 1),
        "initialize output interval": ("constrainf(initial.output_, cfg_.limits_.out_range_)", "initial.output_", 1),
    })
    late_fault = "if (!calc_integral_candidate(error, dt, non_integral, ports, i)) {"
    for name, write in (("error history", "error_prev_ = error;"),
                        ("measurement history", "measure_prev_ = measure;"),
                        ("status", "status_ = Status();")):
        mutants["late " + name + " write"] = (late_fault, late_fault + " " + write, 1)

    mutants.update({
        "FF silently sanitized": (
            "ports->feedforward_ : 0.0f;",
            "(is_finite(ports->feedforward_) ? ports->feedforward_ : 0.0f) : 0.0f;", 1),
        "FF sum overflow hidden": (
            "non_integral += ff_term;",
            "non_integral = constrainf(non_integral + ff_term, cfg_.limits_.out_range_);", 1),
        "FF cache committed early": (
            "if (!is_finite(ff_term))",
            "state_.ff_term_ = ff_term; if (!is_finite(ff_term))", 1),
        "FF observation omitted": ("state_.ff_term_ = ff_term;", "state_.ff_term_ = 0.0f;", 1),
        "FF initialize cache omitted": ("state_.ff_term_ = 0.0f;", "/* FF cache not cleared */", 1),
    })
    golden_mutants = {
        "FF sum omitted": ("non_integral += ff_term;", "non_integral += 0.0f;", 1),
        "FF sign reversed": ("non_integral += ff_term;", "non_integral -= ff_term;", 1),
        "FF missing from conditional baseline": (
            "calc_integral_candidate(error, dt, non_integral, ports, i)",
            "calc_integral_candidate(error, dt, pd_term, ports, i)", 1),
        "FF missing from total output": (
            "calc_output_candidate(non_integral + i.value_", "calc_output_candidate(pd_term + i.value_", 1),
        "feedback clamped before FF": (
            "float non_integral = pd_term;",
            "float non_integral = constrainf(pd_term, cfg_.limits_.out_range_);", 1),
    }

    golden_mutants.update({
        "lower clamp omitted": ("if (val < range.lower_) { return range.lower_; }", "/* no lower clamp */", 1),
        "upper clamp omitted": ("if (val > range.upper_) { return range.upper_; }", "/* no upper clamp */", 1),
        "wrong integral interval": ("constrainf(candidate, cfg_.limits_.i_range_)", "constrainf(candidate, cfg_.limits_.out_range_)", 1),
        "wrong output interval": ("constrainf(requested, cfg_.limits_.out_range_)", "constrainf(requested, cfg_.limits_.i_range_)", 1),
        "positive CI boundary strict": ("base_output >= range.upper_", "base_output > range.upper_", 1),
        "negative CI boundary strict": ("base_output <= range.lower_", "base_output < range.lower_", 1),
        "negative CI assumes symmetry": ("base_output <= range.lower_", "base_output <= -range.upper_", 1),
        "positive CI assumes symmetry": ("base_output >= range.upper_", "base_output >= -range.lower_", 1),
    })
    header = (ROOT / "pid/pid_types.hpp").read_text()
    header_mutants = {
        "output symmetric argument": ("return out_range(-magnitude, magnitude);", "return out_range(-magnitude, 2 * magnitude);", 1),
        "integral symmetric argument": ("return i_range(-magnitude, magnitude);", "return i_range(-magnitude, 2 * magnitude);", 1),
        "output range disabled": ("limits_.out_range_ = {true, lower, upper};", "limits_.out_range_ = {false, lower, upper};", 1),
        "integral range disabled": ("limits_.i_range_ = {true, lower, upper};", "limits_.i_range_ = {false, lower, upper};", 1),
        "output unlimited leaves endpoints": ("limits_.out_range_ = {};", "limits_.out_range_.enabled_ = false;", 1),
        "integral unlimited leaves endpoints": ("limits_.i_range_ = {};", "limits_.i_range_.enabled_ = false;", 1),
        "output unlimited is zero": ("limits_.out_range_ = {};", "limits_.out_range_ = {true, 0, 0};", 1),
        "integral unlimited is zero": ("limits_.i_range_ = {};", "limits_.i_range_ = {true, 0, 0};", 1),
        "output zero is unlimited": ("return out_range(0.0f, 0.0f);", "return out_range(LimitMode::unlimited);", 1),
        "integral zero is unlimited": ("return i_range(0.0f, 0.0f);", "return i_range(LimitMode::unlimited);", 1),
        "output invalid mode sanitized": ("return out_range(1.0f, -1.0f);", "return out_range(LimitMode::unlimited);", 1),
        "integral invalid mode sanitized": ("return i_range(1.0f, -1.0f);", "return i_range(LimitMode::unlimited);", 1),
    }
    for name, (old, new, count) in header_mutants.items():
        if header.count(old) != count:
            raise RuntimeError("stale header mutation anchor: " + name)

    # Diagnose outdated anchors before compiling any mutant.
    for name, (old, new, count) in {**mutants, **golden_mutants}.items():
        if source.count(old) < count:
            raise RuntimeError("stale mutation anchor: " + name)

    with tempfile.TemporaryDirectory(prefix="ctlkit_numeric_mutants_") as directory:
        temp = Path(directory)
        unit, binary = temp / "pid.cpp", temp / "numeric"
        header_path = temp / "inc/pid/pid_types.hpp"
        header_path.parent.mkdir(parents=True)
        header_path.write_text(header)
        base = [args.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                "-I" + str(temp / "inc"), "-I" + str(ROOT)]
        command = base + [str(ROOT / "tests/pid_numeric_test.cpp"), str(unit),
                          str(ROOT / "signal/lpf/core/lpf.cpp"), str(ROOT / "signal/ramp/core/ramp.cpp"),
                          "-o", str(binary)]

        def compile_and_run(text):
            unit.write_text(text)
            compiled = subprocess.run(command, capture_output=True, text=True)
            if compiled.returncode:
                raise RuntimeError("mutant failed to compile:\n" + compiled.stderr)
            return subprocess.run([str(binary)], capture_output=True, text=True)

        baseline = compile_and_run(source)
        if baseline.returncode:
            raise RuntimeError("baseline failed:\n" + baseline.stdout)
        for name, (old, new, count) in mutants.items():
            if old not in source:
                raise RuntimeError("stale mutation anchor: " + name)
            result = compile_and_run(source.replace(old, new, count))
            if not result.returncode or "FAIL " not in result.stdout:
                raise RuntimeError("surviving mutant: " + name)

        for name, (old, new, count) in header_mutants.items():
            header_path.write_text(header.replace(old, new, count))
            result = compile_and_run(source)
            if not result.returncode or "FAIL " not in result.stdout:
                raise RuntimeError("surviving header mutant: " + name)
        header_path.write_text(header)

        golden = temp / "golden"
        golden_command = base + [str(ROOT / "tests/golden_test.cpp"), str(unit),
            str(ROOT / "signal/lpf/core/lpf.cpp"), str(ROOT / "signal/ramp/core/ramp.cpp"),
            str(ROOT / "signal/deadzone/core/deadzone.cpp"), str(ROOT / "planning/smooth_planner/core/smooth_planner.cpp"),
            str(ROOT / "planning/trapezoid/core/planner.cpp"),
            str(ROOT / "planning/trapezoid/core/plan/profile_construction.cpp"),
            str(ROOT / "planning/trapezoid/core/evaluate/phase_reference.cpp"),
            "-I" + str(ROOT), "-o", str(golden)]
        vectors = sorted(str(path) for path in (ROOT / "tests/golden").glob("pid_*.csv"))
        if not vectors:
            raise RuntimeError("missing PID golden vectors")
        for name, mutation in [("baseline", None), *golden_mutants.items()]:
            unit.write_text(source if mutation is None else source.replace(*mutation))
            subprocess.run(golden_command, check=True, capture_output=True, text=True)
            result = subprocess.run([str(golden), *vectors], capture_output=True, text=True)
            if mutation is None:
                if result.returncode:
                    raise RuntimeError("golden baseline failed:\n" + result.stdout)
            elif result.returncode != 1 or "FAIL" not in result.stdout:
                raise RuntimeError("surviving golden mutant: " + name)

        unit.write_text(source)
        for flag in ("-ffast-math", "-ffinite-math-only"):
            result = subprocess.run(base + [flag, "-c", str(unit), "-o", str(temp / "guard.o")],
                                    capture_output=True, text=True)
            if result.returncode == 0 or "PID numerical guards require" not in result.stderr:
                raise RuntimeError("missing finite-math build rejection: " + flag)
    print(f"{args.cxx}: {len(mutants) + len(golden_mutants) + len(header_mutants)} compiled mutations rejected; 2 unsafe math modes rejected")


if __name__ == "__main__":
    main()
