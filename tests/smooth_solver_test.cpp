#include <planning/smooth_planner/solver/smooth_planner_solver.hpp>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

using SmoothSolver = ctl::planning::smooth_planner::Solver;
using SmoothResult = ctl::planning::smooth_planner::Result;
using ctl::signal::SignalError;

int failures = 0;
void expect(bool condition, const char *message) {
    if (!condition) { std::printf("FAIL %s\n", message); ++failures; }
}
void golden(const char *path) {
    std::ifstream input(path);
    expect(input.good(), "golden input opens");
    float rate_max = 0, time_constant = 0;
    double tolerance = -1;
    std::vector<std::string> rows;
    std::string line;
    while (std::getline(input, line)) {
        if (line.rfind("# params: ", 0) == 0) {
            std::istringstream parameters(line.substr(10));
            std::string parameter;
            while (parameters >> parameter) {
                const auto split = parameter.find('=');
                if (parameter.substr(0, split) == "max_rate") { rate_max = std::stof(parameter.substr(split + 1)); }
                else if (parameter.substr(0, split) == "Tf") { time_constant = std::stof(parameter.substr(split + 1)); }
            }
        }
        else if (line.rfind("# tol: ", 0) == 0) { tolerance = std::stod(line.substr(7)); }
        else if (!line.empty() && line[0] != '#') { rows.push_back(line); }
    }
    expect(tolerance >= 0 && !rows.empty(), "golden metadata");
    SmoothSolver filter(rate_max, time_constant);
    for (const auto &row : rows) {
        std::istringstream values(row);
        float raw, dt;
        double expected;
        values >> raw >> dt >> expected;
        expect(!values.fail(), "golden row");
        const auto result = filter.solve(raw, dt);
        expect(result.error_ == SignalError::none, "golden success");
        // Expected values and tolerances come exclusively from committed CSVs.
        expect(std::fabs(static_cast<double>(result.value_) - expected) <= tolerance, "golden value");
        expect(filter.get_state().filter_second_ == result.value_, "committed state equals accepted output");
    }
    std::printf("golden: %s, %zu rows\n", path, rows.size());
}

using State = ctl::planning::smooth_planner::State;
namespace check = ctl::planning::smooth_planner::check;

bool equal(const State &a, const State &b) {
    return a.ramp_ == b.ramp_ && a.filter_first_ == b.filter_first_
        && a.filter_second_ == b.filter_second_;
}

void properties() {
    using Float = std::numeric_limits<float>;
    const float nan = Float::quiet_NaN(), infinity = Float::infinity(), maximum = Float::max();
    SmoothResult empty;
    expect(empty.error_ == SignalError::numerical_failure && std::isnan(empty.value_), "default result unavailable");

    SmoothSolver planner(1, 1);
    const State seed{0.5f, -0.25f, 1};
    expect(planner.set_state(seed) == SignalError::none, "full snapshot injection");
    // Exact copy identities use prescribed values, no calculated expectation.
    expect(equal(planner.get_state(), seed), "all three injected states readable");
    const auto initial = planner.solve(2, 0.125f);
    expect(initial.error_ == SignalError::none, "initial valid step");
    const State saved = planner.get_state();
    auto rejected = [&](float cmd, float dt, SignalError error) {
        const auto result = planner.solve(cmd, dt);
        expect(result.error_ == error && std::isnan(result.value_), "rejected result category and visibility");
        expect(equal(planner.get_state(), saved), "all three states preserved after rejection");
    };
    for (float value : {nan, infinity, -infinity}) {
        rejected(value, 1, SignalError::invalid_input);
        expect(planner.set_state(value) == SignalError::invalid_state, "uniform nonfinite injection rejected");
        for (int field = 0; field != 3; ++field) {
            State invalid = seed;
            if (field == 0) { invalid.ramp_ = value; }
            else if (field == 1) { invalid.filter_first_ = value; }
            else { invalid.filter_second_ = value; }
            expect(planner.set_state(invalid) == SignalError::invalid_state, "every snapshot field checked");
            expect(equal(planner.get_state(), saved), "injection refusal is atomic");
            expect(check::validate_step(1, 1, 0, 0, invalid) == SignalError::invalid_state,
                   "state error precedes dt error");
        }
    }
    for (float dt : {0.0f, -0.0f, -1.0f, nan, infinity, -infinity}) {
        rejected(1, dt, SignalError::invalid_dt);
    }
    auto control = planner;
    rejected(nan, 1, SignalError::invalid_input);
    for (float cmd : {1.0f, -1.0f, 0.5f}) {
        const auto recovered = planner.solve(cmd, 0.125f), baseline = control.solve(cmd, 0.125f);
        // Equal histories and equal external inputs imply equal future histories.
        expect(recovered.error_ == SignalError::none && recovered.value_ == baseline.value_
            && equal(planner.get_state(), control.get_state()), "recovery equals skipped-fault history");
    }

    SmoothSolver large(1, maximum);
    const State large_seed{0, 2, 3};
    expect(large.set_state(large_seed) == SignalError::none, "large snapshot seed");
    const auto failed = large.solve(1, maximum);
    // Ramp's bounds are finite, but Tf+dt = maximum+maximum overflows.
    // A premature core call would move Ramp before this filter failure.
    expect(failed.error_ == SignalError::numerical_failure && std::isnan(failed.value_), "filter arithmetic failure");
    expect(equal(large.get_state(), large_seed), "filter failure does not partially advance Ramp");

    for (float invalid : {-1.0f, -Float::denorm_min(), nan, infinity, -infinity}) {
        for (int field = 0; field != 2; ++field) {
            const float rate = field == 0 ? invalid : 1, time = field == 1 ? invalid : 1;
            SmoothSolver broken(rate, time);
            expect(broken.configuration_error() == SignalError::invalid_configuration, "complete configuration check");
            const auto result = broken.solve(nan, 0);
            expect(result.error_ == SignalError::invalid_configuration && std::isnan(result.value_), "configuration has priority");
            expect(broken.set_state(seed) == SignalError::invalid_configuration, "bad configuration refuses injection");
            broken.reset();
            expect(broken.configuration_error() == SignalError::invalid_configuration, "reset retains configuration fault");
            expect(check::validate_step(rate, time, nan, 0, State{}) == SignalError::invalid_configuration,
                   "standalone step validates configuration first");
        }
    }
    for (float value : {0.0f, -0.0f, Float::denorm_min()}) {
        expect(check::validate_configuration(value, value) == SignalError::none, "zero and positive subnormal configurations valid");
    }

    SmoothSolver frozen(0, 1);
    expect(frozen.set_state(2) == SignalError::none, "uniform finite injection");
    expect(equal(frozen.get_state(), State{2,2,2}), "uniform injection reaches each stage");
    for (float cmd : {-maximum, 0.0f, maximum}) {
        const auto result = frozen.solve(cmd, 1);
        // Zero rate holds Ramp at 2; weights are exactly 1/2, so equal
        // input/state 2 is the fixed-point identity in both filters.
        expect(result.error_ == SignalError::none && result.value_ == 2
            && equal(frozen.get_state(), State{2,2,2}), "zero-rate uniform fixed point");
    }
    SmoothSolver direct(2, 0);
    expect(direct.set_state(seed) == SignalError::none, "passthrough seed");
    const auto direct_result = direct.solve(0.5f, 0.125f);
    // 2*1/8=1/4; command 1/2 is on Ramp's upper boundary. Tf=0
    // makes both LPFs identity maps, independent of their prior states.
    expect(direct_result.error_ == SignalError::none && direct_result.value_ == 0.5f
        && equal(direct.get_state(), State{0.5f,0.5f,0.5f}), "zero time constant preserves Ramp output");

    SmoothSolver branch(maximum, 0);
    expect(branch.set_state(State{-maximum, 0, 0}) == SignalError::none, "extreme branch seed");
    // upper=-maximum+maximum=0; command 1 bypasses the overflowing lower.
    expect(branch.solve(1, 1).error_ == SignalError::none, "unused lower branch does not reject");
    expect(branch.set_state(State{-maximum, 0, 0}) == SignalError::none, "extreme branch reseed");
    expect(branch.solve(0, 1).error_ == SignalError::numerical_failure, "equality checks lower bound");
    expect(equal(branch.get_state(), State{-maximum, 0, 0}), "branch failure preserves complete state");

    planner.reset();
    expect(equal(planner.get_state(), State{}), "reset clears all three states");
    ctl::planning::smooth_planner::SmoothPlanner raw(2, 1);
    raw.set_state(seed);
    expect(equal(raw.get_state(), seed), "raw snapshot getter and injection");
    expect(raw.get_max_rate() == 2 && raw.get_time_constant() == 1, "raw configuration getters");
}

int main(int argc, char **argv) {
    if (argc != 2) { return 2; }
    golden(argv[1]);
    properties();
    return failures ? 1 : 0;
}
