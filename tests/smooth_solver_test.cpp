#include <planning/smooth_planner/solver/smooth_planner_solver.hpp>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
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

std::uint32_t bits(float value) {
    std::uint32_t word;
    std::memcpy(&word, &value, sizeof(word));
    return word;
}

bool same_bits(const State &a, const State &b) {
    return bits(a.ramp_) == bits(b.ramp_) && bits(a.filter_first_) == bits(b.filter_first_)
        && bits(a.filter_second_) == bits(b.filter_second_);
}

// Spec formulas from docs/public/spec/smooth_planner.md ("计算"), ramp.md and lpf.md, in the
// documented operand order; each filter forms its own alpha as LPF::calc does. Built with
// -ffp-contract=off, so every comparison below is bitwise. branches counts upper/lower/pass.
float model_step(float rate, float time_constant, State &m, float cmd, float dt, int *branches = nullptr) {
    const float step = rate * dt;
    float out = cmd;
    int branch = 2;
    if (cmd > m.ramp_ + step) { out = m.ramp_ + step; branch = 0; }
    else if (cmd < m.ramp_ - step) { out = m.ramp_ - step; branch = 1; }
    if (branches) { ++branches[branch]; }
    m.ramp_ = out;
    const float alpha_first = dt / (time_constant + dt);
    m.filter_first_ = alpha_first * out + (1.0f - alpha_first) * m.filter_first_;
    const float alpha_second = dt / (time_constant + dt);
    m.filter_second_ = alpha_second * m.filter_first_ + (1.0f - alpha_second) * m.filter_second_;
    return m.filter_second_;
}

struct Step {
    float cmd, dt;
};

// dt alternates, repeats and returns to earlier values, so kept factors are reused, replaced and
// rebuilt. With Tf = 0.0057, rewriting either filter weight rounds differently at dt = 0.0013
// and 0.0031 (checked in binary32). At rate 97 the commands hit both Ramp bounds and pass through.
const Step steps[] = {
    {0.25f, 0.0013f}, {1.3f, 0.0013f}, {1.3f, 0.0007f}, {-0.9f, 0.0007f}, {-0.9f, 0.0013f},
    {-0.8f, 0.0031f}, {2.7f, 0.0013f}, {0.3f, 0.0031f}, {0.3f, 0.0031f},
};

void coefficients() {
    using Float = std::numeric_limits<float>;
    const float nan = Float::quiet_NaN(), infinity = Float::infinity(), maximum = Float::max();
    const State seed{0.2f, 0.1f, 0.0f};
    for (float time_constant : {0.0057f, 0.0041f, 0.0f}) {
        const float rate = 97.0f;
        SmoothSolver cached(rate, time_constant);
        expect(cached.set_state(seed) == SignalError::none, "coefficient seed");
        State model = seed;
        int branches[3] = {0, 0, 0};
        for (const auto &step : steps) {
            // A fresh solver holds no factors; seeded with the same state it must give the same bits.
            SmoothSolver fresh(rate, time_constant);
            expect(fresh.set_state(cached.get_state()) == SignalError::none, "twin seed");
            const auto result = cached.solve(step.cmd, step.dt);
            const auto twin = fresh.solve(step.cmd, step.dt);
            const float expected = model_step(rate, time_constant, model, step.cmd, step.dt, branches);
            expect(result.error_ == SignalError::none && bits(result.value_) == bits(expected)
                && same_bits(cached.get_state(), model), "kept factors follow the spec formulas");
            expect(twin.error_ == SignalError::none && bits(twin.value_) == bits(result.value_)
                && same_bits(fresh.get_state(), cached.get_state()), "kept factors equal fresh factors");
        }
        expect(branches[0] && branches[1] && branches[2], "steps cover both bounds and pass-through");
    }

    // Tf + dt overflows only for Tf = dt = maximum. The rejected dt must not be remembered as
    // prepared: the same dt again must fail again, and the earlier dt must still work.
    SmoothSolver large(1, maximum);
    expect(large.solve(1, 1).error_ == SignalError::none, "large configuration accepts dt 1");
    const State saved = large.get_state();
    for (int repeat = 0; repeat != 2; ++repeat) {
        expect(large.solve(1, maximum).error_ == SignalError::numerical_failure
            && same_bits(large.get_state(), saved), "repeated overflowing dt rejected again");
    }
    State model = saved;
    const float expected = model_step(1, maximum, model, 1, 1);
    const auto resumed = large.solve(1, 1);
    expect(resumed.error_ == SignalError::none && bits(resumed.value_) == bits(expected)
        && same_bits(large.get_state(), model), "earlier dt resumes");

    // Error twin: the solver reports what the standalone complete check reports for the same
    // configuration, command, snapshot and dt; on success it gives the spec formulas' bits,
    // otherwise NaN and no state change. The grid reaches both overflowing Ramp bounds and the
    // overflowing filter denominator; dt = maximum appears twice in a row to repeat a rejected dt.
    const State states[] = {{0, 0, 0}, {maximum, 0, 0}, {-maximum, 0, 0}, {1, -maximum, maximum}};
    for (float rate : {0.0f, 97.0f, maximum}) {
        for (float time_constant : {0.0f, 0.0057f, maximum}) {
            SmoothSolver planner(rate, time_constant);
            for (const auto &state : states) {
                for (float cmd : {0.0f, 1.5f, -maximum, maximum, nan, infinity}) {
                    for (float dt : {0.0013f, maximum, maximum, 1.0f, Float::denorm_min(), 0.0f, -1.0f, nan, infinity}) {
                        expect(planner.set_state(state) == SignalError::none, "grid seed");
                        const auto error = check::validate_step(rate, time_constant, cmd, dt, state);
                        const auto result = planner.solve(cmd, dt);
                        expect(result.error_ == error, "solver error equals standalone check");
                        if (error == SignalError::none) {
                            State grid_model = state;
                            const float value = model_step(rate, time_constant, grid_model, cmd, dt);
                            expect(bits(result.value_) == bits(value) && same_bits(planner.get_state(), grid_model),
                                   "accepted grid step follows the spec formulas");
                        } else {
                            expect(std::isnan(result.value_) && same_bits(planner.get_state(), state),
                                   "rejected grid step keeps state");
                        }
                    }
                }
            }
        }
    }
    std::puts("kept factors and error twin completed");
}

int main(int argc, char **argv) {
    if (argc != 2) { return 2; }
    golden(argv[1]);
    properties();
    coefficients();
    return failures ? 1 : 0;
}
