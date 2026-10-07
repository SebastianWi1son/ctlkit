"""Build real consumers with only the selected module and its dependencies."""

import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]

CONSUMERS = {
    "shared": """
#include <common/numeric_predicates.hpp>
int main() {
    return ctl::shared::is_finite(0.0f) ? 0 : 1;
}
""",
    "all": """
#include <pid/pid.hpp>
#include <signal/deadzone/core/deadzone.hpp>
#include <planning/smooth_planner/core/smooth_planner.hpp>
#include <version.hpp>
int main() {
    ctl::pid::PID controller(ctl::pid::Config{});
    ctl::signal::Deadzone deadzone;
    ctl::planning::SmoothPlanner planner(1.0f, 0.125f);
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
#include <signal/shared/input_checks.hpp>
#include <signal/lpf/solver/check/numerics.hpp>
#include <signal/ramp/solver/check/numerics.hpp>
#include <signal/deadzone/solver/check/input.hpp>
#include <signal/ramp/core/ramp.hpp>
#include <signal/deadzone/core/deadzone.hpp>
int main() {
    ctl::signal::LPF filter(0.125f);
    ctl::signal::Ramp ramp(1.0f);
    ctl::signal::Deadzone deadzone;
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
    const auto filter_check = ctl::signal::check::validate_lpf_numerics(0.125f, 0.5f, 0.0f, 0.125f);
    const auto ramp_check = ctl::signal::check::validate_ramp_numerics(1.0f, 0.5f, 0.0f, 0.125f);
    const auto deadzone_check = ctl::signal::check::validate_deadzone_request(-1.0f, 0.5f);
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
#include <pid/pid.hpp>
int main() {
    ctl::pid::PID controller(ctl::pid::Config{}.kp(1.0f));
    const bool initialized = controller.initialize(ctl::pid::InitialState{});
    const float output = controller.calc(0.5f, 0.0f, 0.125f);
    (void)initialized;
    (void)output;
    return 0;
}
""",
    "planning": """
#include <planning/smooth_planner/core/smooth_planner.hpp>
#include <planning/smooth_planner/solver/check/checks.hpp>
#include <planning/trapezoid/solver/solver.hpp>
#include <planning/trapezoid/solver/check/configuration.hpp>
#include <planning/trapezoid/solver/check/input.hpp>
#include <planning/trapezoid/solver/check/profile.hpp>
#include <planning/trapezoid/solver/check/evaluate.hpp>
#include <planning/trapezoid/solver/check/evaluate_numerics.hpp>
#include <planning/trapezoid/solver/check/plan_numerics.hpp>
int main() {
    ctl::planning::SmoothPlanner planner(1.0f, 0.125f);
    planner.set_state(0.5f);
    const float output = planner.calc(1.0f, 0.125f);
    const auto smooth_config = ctl::planning::smooth::check::validate_configuration_finite(1.0f, 0.125f);
    const auto smooth_state = ctl::planning::smooth::check::validate_state({0.0f, 0.0f, 0.0f});
    const auto smooth_candidate = ctl::planning::smooth::check::validate_candidate({0.0f, 0.0f, 0.0f});
    const auto smooth_numerics = ctl::planning::smooth::check::validate_step_numerics(1.0f, 0.125f,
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


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cxx", default="g++")
    parser.add_argument("--std", choices=("17",), default="17")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="ctlkit_module_consumers_") as temporary:
        for module, source in CONSUMERS.items():
            workspace = Path(temporary) / module
            workspace.mkdir()
            dependencies = ["signal"] if module not in ("signal", "all", "shared") else []
            modules = dependencies + [module]
            cmake = "cmake_minimum_required(VERSION 3.16)\nproject(consumer LANGUAGES CXX)\n"
            for name in modules:
                directory = ROOT if name == "all" else ROOT / ("common" if name == "shared" else name)
                cmake += f'add_subdirectory("{directory}" "{name}")\n'
            cmake += "add_executable(consumer consumer.cpp)\n"
            target = "ctl" if module == "all" else module
            cmake += f"target_link_libraries(consumer PRIVATE ctlkit::{target})\n"
            (workspace / "CMakeLists.txt").write_text(cmake)
            (workspace / "consumer.cpp").write_text(source)
            build = workspace / "build"
            run(["cmake", "-S", str(workspace), "-B", str(build),
                 "-DCMAKE_CXX_COMPILER=" + args.cxx, "-DCMAKE_CXX_STANDARD=" + args.std,
                 "-DCMAKE_CXX_STANDARD_REQUIRED=ON", "-DCMAKE_CXX_EXTENSIONS=OFF",
                 "-DCMAKE_CXX_FLAGS=-Wall -Wextra -Werror"])
            run(["cmake", "--build", str(build), "--parallel", "2"])
            print(f"{module}: isolated consumer compiled and linked", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
