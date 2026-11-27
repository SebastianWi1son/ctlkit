"""Build real consumers with only the selected module and its dependencies."""

import argparse
import json
import shlex
import shutil
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]

CONSUMERS = {
    "shared": """
#include <common/numeric_predicates.hpp>
int main() {
    return std::isfinite(0.0f) ? 0 : 1;
}
""",
    "all": """
#include <pid/solver/pid_solver.hpp>
#include <signal/deadzone/core/deadzone.hpp>
#include <planning/smooth_planner/core/smooth_planner.hpp>
#include <version.hpp>
int main() {
    ctl::pid::PID controller(ctl::pid::Config{});
    ctl::signal::deadzone::Deadzone deadzone;
    ctl::planning::smooth_planner::SmoothPlanner planner(1.0f, 0.125f);
    const float shaped = deadzone.calc(0.5f);
    const float planned = planner.calc(0.5f, 0.125f);
    const float output = controller.calc(0.5f, 0.0f, 0.125f);
    (void)shaped;
    (void)planned;
    const char *version = CTL_VERSION_STRING;
    (void)output;
    (void)version;
    return 0;
}
""",
    "signal": """
#include <signal/lpf/core/lpf.hpp>
#include <signal/lpf/solver/lpf_solver.hpp>
#include <signal/shared/input_checks.hpp>
#include <signal/lpf/solver/check/step.hpp>
#include <signal/ramp/solver/check/step.hpp>
#include <signal/deadzone/solver/check/input.hpp>
#include <signal/ramp/core/ramp.hpp>
#include <signal/deadzone/core/deadzone.hpp>
int main() {
    ctl::signal::lpf::LPF filter(0.125f);
    ctl::signal::ramp::Ramp ramp(1.0f);
    ctl::signal::deadzone::Deadzone deadzone;
    const auto config = ctl::signal::check::validate_configuration_finite(0.125f);
    const auto input = ctl::signal::check::validate_input(0.5f);
    const auto state = ctl::signal::check::validate_state(0.0f);
    const auto dt = ctl::signal::check::validate_dt(0.125f);
    const auto checked_output = ctl::signal::check::validate_output(0.5f);
    (void)config;
    (void)input;
    (void)state;
    (void)dt;
    (void)checked_output;
    const auto filter_check = ctl::signal::lpf::check::validate_step(0.125f, 0.5f, 0.0f, 0.125f);
    const auto ramp_check = ctl::signal::ramp::check::validate_step(1.0f, 0.5f, 0.0f, 0.125f);
    const auto deadzone_check = ctl::signal::deadzone::check::validate_request(-1.0f, 0.5f);
    (void)filter_check;
    (void)ramp_check;
    (void)deadzone_check;
    filter.reset();
    ramp.reset();
    const float filtered = filter.calc(0.5f, 0.125f);
    const float limited = ramp.calc(0.5f, 0.125f);
    const float output = deadzone.calc(0.5f);
    (void)filtered;
    (void)limited;
    (void)output;
    return 0;
}
""",
    "pid": """
#include <pid/solver/pid_solver.hpp>
#include <pid/core/pid.hpp>
int main() {
    ctl::pid::PID controller(ctl::pid::Config{}.kp(1.0f));
    const bool initialized = controller.initialize(ctl::pid::InitialState{});
    const float output = controller.calc(0.5f, 0.0f, 0.125f);
    const auto result = controller.solve(0.5f, 0.0f, 0.125f);
    const auto candidate = ctl::pid::Core::calc(ctl::pid::Config{}.kp(1.0f),
        ctl::pid::History{}, ctl::pid::StepInput{0.5f, 0.0f, 0.125f});
    (void)initialized;
    (void)output;
    const ctl::pid::PeriodPolicy policy{0.0625f, 0.25f, 0.125f, ctl::pid::PeriodAction::reject};
    ctl::pid::PID checked(ctl::pid::Config{}.kp(1.0f), policy);
    const auto rejected = checked.solve(0.5f, 0.0f, 0.5f);
    return result.error_ == ctl::pid::Error::none && candidate.error_ == ctl::pid::CoreError::none
        && rejected.error_ == ctl::pid::Error::invalid_dt ? 0 : 1;
}
""",
    "planning": """
#include <planning/smooth_planner/core/smooth_planner.hpp>
#include <planning/smooth_planner/solver/check/checks.hpp>
#include <planning/trapezoid/solver/trapezoid_solver.hpp>
#include <planning/trapezoid/solver/solve/target_decision.hpp>
#include <planning/trapezoid/solver/check/configuration.hpp>
#include <planning/trapezoid/solver/check/input.hpp>
#include <planning/trapezoid/solver/check/profile.hpp>
#include <planning/trapezoid/solver/check/evaluate.hpp>
#include <planning/trapezoid/solver/check/evaluate_numerics.hpp>
#include <planning/trapezoid/solver/check/plan_numerics.hpp>
int main() {
    ctl::planning::smooth_planner::SmoothPlanner planner(1.0f, 0.125f);
    planner.set_state(0.5f);
    const float output = planner.calc(1.0f, 0.125f);
    const auto smooth_config = ctl::planning::smooth_planner::check::validate_configuration_finite(1.0f, 0.125f);
    const auto smooth_state = ctl::planning::smooth_planner::check::validate_state({0.0f, 0.0f, 0.0f});
    const auto smooth_candidate = ctl::planning::smooth_planner::check::validate_candidate({0.0f, 0.0f, 0.0f});
    const auto smooth_numerics = ctl::planning::smooth_planner::check::validate_step_numerics(1.0f, 0.125f,
        0.0f, 0.125f, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f});
    (void)smooth_config;
    (void)smooth_state;
    (void)smooth_candidate;
    (void)smooth_numerics;
    namespace tp = ctl::planning::trapezoid;
    const auto decision = tp::decide_target(0.0f, 0.25f, {2.0f, 1.0f}, 1.0f, tp::BrakingPolicy::bypass);
    const auto configuration = tp::check::validate_constraints({2.0f, 1.0f});
    const auto initial = tp::check::validate_initial_state(0.0f, 1.0f, {2.0f, 1.0f});
    const auto target = tp::check::validate_target(0.25f);
    const auto dt = tp::check::validate_dt(0.125f);
    const auto profile = tp::check::validate_profile_structure(tp::RateTrapezoidProfile{});
    const auto elapsed = tp::check::validate_elapsed(0.0f);
    const auto reference = tp::check::validate_reference({0.5f, -1.0f, 0.0f});
    const auto numerics = tp::check::validate_plan_base_numerics(0.0f, 1.0f, {2.0f, 1.0f}, 0.0f);
    (void)output;
    (void)decision;
    (void)configuration;
    (void)initial;
    (void)target;
    (void)dt;
    (void)profile;
    (void)elapsed;
    (void)reference;
    const auto timing = tp::check::validate_plan_timing_numerics(0.0f, 1.0f, {2.0f, 1.0f}, 0.0f);
    const auto evaluation = tp::check::validate_profile_evaluation_numerics(tp::RateTrapezoidProfile{}, 0.0f);
    const auto phase_evaluation = tp::check::validate_phase_evaluation_numerics(tp::Phase{}, 0.0f);
    (void)evaluation;
    (void)phase_evaluation;
    (void)timing;
    (void)numerics;
    return 0;
}
""",
}


def run(command):
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(" ".join(command) + "\n" + result.stdout + result.stderr)


# Dependency expectations come from the documented target graph, not CMake output.
COMPONENT_SOURCES = {
    "common": set(), "shared": set(), "lpf": set(), "ramp": set(),
    "deadzone": set(), "signal_shared": set(), "smooth_planner": set(),
    "pid": {"pid/core/pid.cpp", "pid/solver/pid_solver.cpp"},
    "trapezoid": {"planning/trapezoid/core/trapezoid.cpp",
        "planning/trapezoid/core/plan/profile_construction.cpp",
        "planning/trapezoid/core/evaluate/phase_reference.cpp",
        "planning/trapezoid/solver/trapezoid_solver.cpp",
        "planning/trapezoid/solver/solve/plan.cpp"},
}
# Header-only dependencies also matter even when they produce no object files.
DIRECT_DEPENDENCIES = {
    "common": set(), "shared": set(),
    "lpf": {"common"}, "ramp": {"common"}, "deadzone": {"common"},
    "signal_shared": {"common"}, "smooth_planner": {"lpf", "ramp", "common"},
    "pid": {"lpf", "common"}, "trapezoid": {"common"},
    "signal": {"lpf", "ramp", "deadzone", "signal_shared"},
    "planning": {"smooth_planner", "trapezoid"},
    "all": {"pid", "signal", "planning"},
}

DEPENDENCIES = {
    "pid": {"lpf"}, "smooth_planner": {"lpf", "ramp"},
    "signal": {"lpf", "ramp", "deadzone", "signal_shared"},
    "planning": {"smooth_planner", "trapezoid", "lpf", "ramp"},
    "all": {"pid", "lpf", "ramp", "deadzone", "signal_shared", "smooth_planner", "trapezoid"},
}
DIRECTORIES = {
    "common": "common", "shared": "common", "all": ".",
    "pid": "pid", "signal": "signal", "planning": "planning",
    "lpf": "signal/lpf", "ramp": "signal/ramp", "deadzone": "signal/deadzone",
    "signal_shared": "signal/shared", "smooth_planner": "planning/smooth_planner",
    "trapezoid": "planning/trapezoid",
}
CONSUMERS["common"] = CONSUMERS["shared"].replace("ctl::shared", "ctl::common")
CONSUMERS["signal_shared"] = """
#include <signal/shared/input_checks.hpp>
int main() {
    return ctl::signal::check::validate_input(0.0f) == ctl::signal::SignalError::none ? 0 : 1;
}
"""
for name, class_name, config, calc, check_header, check_call in (
    ("lpf", "LPF", "0.125f", "0.5f, 0.125f", "step", "validate_step(0.125f, 0.5f, 0.0f, 0.125f)"),
    ("ramp", "Ramp", "1.0f", "0.5f, 0.125f", "step", "validate_step(1.0f, 0.5f, 0.0f, 0.125f)"),
    ("deadzone", "Deadzone", "", "0.5f", "input", "validate_request(0.0f, 0.5f)"),
):
    CONSUMERS[name] = f"""
#include <signal/{name}/core/{name}.hpp>
#include <signal/{name}/solver/check/{check_header}.hpp>
int main() {{
    ctl::signal::{name}::{class_name} component{{{config}}};
    const float output = component.calc({calc});
    (void)output;
    return ctl::signal::{name}::check::{check_call} == ctl::signal::SignalError::none ? 0 : 1;
}}
"""
for name, config in (("lpf", "0.125f"), ("ramp", "1.0f")):
    CONSUMERS[name] = CONSUMERS[name].replace(
        f"#include <signal/{name}/core/{name}.hpp>",
        f"#include <signal/{name}/core/{name}.hpp>\n#include <signal/{name}/solver/{name}_solver.hpp>")
    CONSUMERS[name] = CONSUMERS[name].replace(
        "    (void)output;",
        f"    (void)output;\n    ctl::signal::{name}::Solver solver({config});\n"
        "    if (solver.solve(0.5f, 0.125f).error_ != ctl::signal::SignalError::none) { return 1; }")
CONSUMERS["deadzone"] = CONSUMERS["deadzone"].replace(
    "#include <signal/deadzone/core/deadzone.hpp>",
    "#include <signal/deadzone/core/deadzone.hpp>\n#include <signal/deadzone/solver/deadzone_solver.hpp>")
CONSUMERS["deadzone"] = CONSUMERS["deadzone"].replace(
    "    (void)output;",
    "    (void)output;\n    const ctl::signal::deadzone::Solver solver(0.5f, false);\n"
    "    if (solver.solve(0.25f).error_ != ctl::signal::SignalError::none) { return 1; }")
CONSUMERS["smooth_planner"] = """
#include <planning/smooth_planner/core/smooth_planner.hpp>
#include <planning/smooth_planner/solver/check/checks.hpp>
int main() {
    ctl::planning::smooth_planner::SmoothPlanner planner(1.0f, 0.125f);
    const float output = planner.calc(0.5f, 0.125f);
    (void)output;
    return ctl::planning::smooth_planner::check::validate_configuration_finite(1.0f, 0.125f)
        == ctl::signal::SignalError::none ? 0 : 1;
}
"""
CONSUMERS["smooth_planner"] = CONSUMERS["smooth_planner"].replace(
    "#include <planning/smooth_planner/core/smooth_planner.hpp>",
    "#include <planning/smooth_planner/core/smooth_planner.hpp>\n#include <planning/smooth_planner/solver/smooth_planner_solver.hpp>")
CONSUMERS["smooth_planner"] = CONSUMERS["smooth_planner"].replace(
    "    (void)output;",
    "    (void)output;\n    ctl::planning::smooth_planner::Solver solver(1.0f, 0.125f);\n"
    "    if (solver.solve(0.5f, 0.125f).error_ != ctl::signal::SignalError::none) { return 1; }")
CONSUMERS["trapezoid"] = """
#include <planning/trapezoid/solver/trapezoid_solver.hpp>
#include <planning/trapezoid/solver/solve/target_decision.hpp>
#include <planning/trapezoid/solver/check/configuration.hpp>
int main() {
    namespace tp = ctl::planning::trapezoid;
    const auto result = tp::decide_target(0.0f, 1.0f, {2.0f, 1.0f}, 0.0f, tp::BrakingPolicy::bypass);
    (void)result;
    tp::RateTrapezoidSolver solver({2.0f, 1.0f});
    if (solver.initialize(0.0f) != tp::SolverError::none) { return 1; }
    const auto tick = solver.solve(1.0f, 0.25f);
    if (tick.error_ != tp::SolverError::none || !solver.initialized()) { return 1; }
    solver.reset();
    if (solver.initialized()) { return 1; }
    return tp::check::validate_constraints({2.0f, 1.0f}) == tp::SolverError::none ? 0 : 1;
}
"""


def verify_consumer(root, workspace, module, args, via_root=False, preloaded=False):
    workspace.mkdir()
    cmake = "cmake_minimum_required(VERSION 3.16)\nproject(consumer LANGUAGES CXX)\n"
    cmake += "set(CMAKE_EXPORT_COMPILE_COMMANDS ON)\n"
    if preloaded:
        cmake += f'add_subdirectory("{root / "signal/lpf"}" "preloaded_lpf")\n'
    directory = root if via_root else root / DIRECTORIES[module]
    cmake += f'add_subdirectory("{directory}" "ctlkit")\n'
    cmake += "add_executable(consumer consumer.cpp header_probe.cpp)\n"
    target = "ctl" if module == "all" else module
    cmake += f"target_link_libraries(consumer PRIVATE ctlkit::{target})\n"
    cmake += f'file(GENERATE OUTPUT "${{CMAKE_BINARY_DIR}}/dependencies.txt" CONTENT "$<TARGET_PROPERTY:ctlkit::{target},INTERFACE_LINK_LIBRARIES>")\n'
    (workspace / "CMakeLists.txt").write_text(cmake)
    (workspace / "consumer.cpp").write_text(CONSUMERS[module])
    includes = "\n".join(line for line in CONSUMERS[module].splitlines() if line.startswith("#include"))
    # Include each consumed header in two units. Missing inline definitions must fail linking.
    (workspace / "header_probe.cpp").write_text(includes + "\nvoid header_probe() {}\n")
    build = workspace / "build"
    run(["cmake", "-S", str(workspace), "-B", str(build),
         "-DCMAKE_CXX_COMPILER=" + args.cxx, "-DCMAKE_CXX_STANDARD=" + args.std,
         "-DCMAKE_CXX_STANDARD_REQUIRED=ON", "-DCMAKE_CXX_EXTENSIONS=OFF",
         "-DCMAKE_CXX_FLAGS=-Wall -Wextra -Werror"])
    run(["cmake", "--build", str(build), "--target", "consumer", "--parallel", "2"])
    run([str(build / "consumer")])
    actual_dependencies = {name.removeprefix("ctlkit::") for name in
        (build / "dependencies.txt").read_text().split(";") if name}
    if actual_dependencies != DIRECT_DEPENDENCIES[module]:
        raise RuntimeError(f"{module}: dependency mismatch: {sorted(actual_dependencies)}")
    built = set()
    for entry in json.loads((build / "compile_commands.json").read_text()):
        file = Path(entry["file"]).resolve()
        arguments = entry.get("arguments") or shlex.split(entry["command"])
        # Contraction is disabled privately for compiled library sources only; the consumer's
        # own units, which also compile the header-only components, keep their own settings.
        library_source = file.is_relative_to(root)
        if ("-ffp-contract=off" in arguments) != library_source:
            raise RuntimeError(f"{module}: contraction flag mismatch in {file.name}: expected "
                               f"{'present' if library_source else 'absent'}")
        if not library_source:
            continue
        object_file = Path(entry["directory"]) / arguments[arguments.index("-o") + 1]
        if object_file.exists():
            built.add(str(file.relative_to(root)))
    expected = set(COMPONENT_SOURCES.get(module, set()))
    for dependency in DEPENDENCIES.get(module, set()):
        expected.update(COMPONENT_SOURCES[dependency])
    if built != expected:
        raise RuntimeError(f"{module}: object-set mismatch: extra={sorted(built - expected)}, missing={sorted(expected - built)}")
    print(f"{module}: {'root target' if via_root else 'isolated'} consumer ran; {len(built)} exact source objects", flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cxx", default="g++")
    parser.add_argument("--std", choices=("17",), default="17")
    parser.add_argument("--selftest", action="store_true", help="Inject an unrelated dependency; the dependency check must reject it")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="ctlkit_module_consumers_") as temporary:
        temporary = Path(temporary)
        for module in CONSUMERS:
            verify_consumer(ROOT, temporary / module, module, args)
        # Root add_subdirectory declares all targets; building the requested
        # consumer must still compile only its own transitive dependencies.
        for module in ("pid", "lpf", "ramp", "deadzone", "smooth_planner", "trapezoid"):
            verify_consumer(ROOT, temporary / (module + "_root"), module, args, via_root=True)
        verify_consumer(ROOT, temporary / "preloaded", "pid", args, preloaded=True)
        if args.selftest:
            changed = temporary / "mutant"
            changed.mkdir()
            for directory in ("common", "pid", "signal"):
                shutil.copytree(ROOT / directory, changed / directory)
            config = changed / "pid/CMakeLists.txt"
            config.write_text(config.read_text().replace(
                "ctlkit::lpf ctlkit::common)",
                "ctlkit::lpf ctlkit::common ctlkit::signal)"))
            # Deliberately restore the former broad dependency while retaining
            # valid CMake configuration, linking and runtime behaviour.
            with config.open("a") as stream:
                stream.write('\nadd_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../signal ${CMAKE_CURRENT_BINARY_DIR}/all_signal)\n')
            try:
                verify_consumer(changed, temporary / "defect", "pid", args)
            except RuntimeError as error:
                if "dependency mismatch:" not in str(error) or "signal" not in str(error):
                    raise
                print("PID broad dependency mutation: detected", flush=True)
            else:
                raise RuntimeError("surviving broad dependency mutation")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
