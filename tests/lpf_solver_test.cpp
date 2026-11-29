#include <signal/lpf/solver/lpf_solver.hpp>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

using LPFSolver = ctl::signal::lpf::Solver;
using LPFResult = ctl::signal::lpf::Result;
using ctl::signal::SignalError;

int failures = 0;
void expect(bool condition, const char *message) {
    if (!condition) { std::printf("FAIL %s\n", message); ++failures; }
}
void golden(const char *path) {
    std::ifstream input(path);
    expect(input.good(), "golden input opens");
    float time_constant = 0;
    double tolerance = -1;
    std::vector<std::string> rows;
    std::string line;
    while (std::getline(input, line)) {
        if (line.rfind("# params: Tf=", 0) == 0) { time_constant = std::stof(line.substr(13)); }
        else if (line.rfind("# tol: ", 0) == 0) { tolerance = std::stod(line.substr(7)); }
        else if (!line.empty() && line[0] != '#') { rows.push_back(line); }
    }
    expect(tolerance >= 0 && !rows.empty(), "golden metadata");
    LPFSolver filter(time_constant);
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
        expect(filter.get_state() == result.value_, "committed state equals accepted output");
    }
    std::printf("golden: %s, %zu rows\n", path, rows.size());
}

void properties() {
    using Float = std::numeric_limits<float>;
    const float nan = Float::quiet_NaN();
    const float infinity = Float::infinity();
    const float maximum = Float::max();

    LPFResult empty;
    expect(empty.error_ != SignalError::none && std::isnan(empty.value_), "default result is unavailable");

    LPFSolver filter(1.0f);
    expect(filter.set_state(1.0f) == SignalError::none, "finite injection");
    // Injection is an exact identity, not an approximate numerical oracle.
    expect(filter.get_state() == 1.0f, "injection stored exactly");
    const auto initial = filter.solve(2.0f, 1.0f);
    expect(initial.error_ == SignalError::none, "valid initial tick");
    const float saved = filter.get_state();
    auto rejected = [&](float raw, float dt, SignalError error) {
        const auto result = filter.solve(raw, dt);
        expect(result.error_ == error, "rejection error category");
        expect(std::isnan(result.value_), "rejected result is NaN");
        expect(filter.get_state() == saved, "rejected tick preserves state");
    };
    rejected(nan, 1, SignalError::invalid_input);
    rejected(infinity, 1, SignalError::invalid_input);
    rejected(1, 0, SignalError::invalid_dt);
    rejected(1, -0.0f, SignalError::invalid_dt);
    rejected(1, -1, SignalError::invalid_dt);
    rejected(1, nan, SignalError::invalid_dt);
    expect(filter.set_state(infinity) == SignalError::invalid_state, "nonfinite injection rejected");
    expect(filter.get_state() == saved, "rejected injection preserves state");

    LPFSolver baseline = filter;
    rejected(nan, 1, SignalError::invalid_input);
    const auto recovered = filter.solve(3, 1);
    const auto control = baseline.solve(3, 1);
    // Equal histories and equal independent inputs must produce equal state.
    expect(recovered.error_ == SignalError::none && recovered.value_ == control.value_, "recovery equals skipped-fault history");

    LPFSolver large(maximum);
    expect(large.set_state(1) == SignalError::none, "large configuration seed");
    const auto failed = large.solve(1, maximum);
    // maximum + maximum necessarily exceeds the binary32 finite range.
    expect(failed.error_ == SignalError::numerical_failure && std::isnan(failed.value_), "denominator overflow reported");
    expect(large.get_state() == 1, "numerical failure preserves state");

    for (float config : {-1.0f, nan, infinity, -infinity}) {
        LPFSolver invalid(config);
        expect(invalid.configuration_error() == SignalError::invalid_configuration, "configuration error observable");
        const auto result = invalid.solve(nan, 0);
        expect(result.error_ == SignalError::invalid_configuration && std::isnan(result.value_), "configuration has priority");
        expect(invalid.set_state(1) == SignalError::invalid_configuration, "invalid configuration refuses injection");
        invalid.reset();
        expect(invalid.configuration_error() == SignalError::invalid_configuration, "reset preserves configuration fault");
    }
    LPFSolver zero(-0.0f);
    expect(zero.configuration_error() == SignalError::none, "negative zero is valid");
    LPFSolver tiny(Float::denorm_min());
    expect(tiny.configuration_error() == SignalError::none, "positive subnormal configuration is valid");
    filter.reset();
    // Reset's specified identity is an exact zero state.
    expect(filter.get_state() == 0.0f, "reset clears history");
    std::puts("lifecycle/error properties completed");
}

std::uint32_t bits(float value) {
    std::uint32_t word;
    std::memcpy(&word, &value, sizeof(word));
    return word;
}

// Spec formula from docs/public/spec/lpf.md ("计算"), in the documented operand order. Built with
// -ffp-contract=off, so the solver and this model perform the same binary32 operations and every
// comparison below is bitwise.
float model_step(float time_constant, float &previous, float raw, float dt) {
    const float alpha = dt / (time_constant + dt);
    previous = alpha * raw + (1.0f - alpha) * previous;
    return previous;
}

struct Step {
    float raw, dt;
};

// dt alternates, repeats and returns to earlier values, so kept weights are reused, replaced and
// rebuilt. With Tf = 0.0057, rewriting dt / (Tf + dt) as 1 / (Tf / dt + 1), or 1 - alpha as
// Tf / (Tf + dt), rounds differently at dt = 0.0013 and 0.0031 (checked in binary32).
const Step steps[] = {
    {1.3f, 0.0013f}, {1.3f, 0.0013f}, {-0.9f, 0.0007f}, {-0.9f, 0.0007f},
    {2.7f, 0.0013f}, {2.7f, 0.0031f}, {0.3f, 0.0013f}, {0.3f, 0.0031f},
};

void coefficients() {
    for (float time_constant : {0.0057f, 0.0041f, 0.0f}) {
        LPFSolver cached(time_constant);
        float previous = 0.0f;
        for (const auto &step : steps) {
            // A fresh solver holds no weights; seeded with the same state it must give the same bits.
            LPFSolver fresh(time_constant);
            expect(fresh.set_state(cached.get_state()) == SignalError::none, "twin seed");
            const auto result = cached.solve(step.raw, step.dt);
            const auto twin = fresh.solve(step.raw, step.dt);
            const float expected = model_step(time_constant, previous, step.raw, step.dt);
            expect(result.error_ == SignalError::none && bits(result.value_) == bits(expected)
                && bits(cached.get_state()) == bits(expected), "kept weights follow the spec formula");
            expect(twin.error_ == SignalError::none && bits(twin.value_) == bits(result.value_),
                   "kept weights equal fresh weights");
        }
    }

    using Float = std::numeric_limits<float>;
    const float nan = Float::quiet_NaN(), infinity = Float::infinity(), maximum = Float::max();
    // Tf + dt overflows only for Tf = dt = maximum. The rejected dt must not be remembered as
    // prepared: the same dt again must fail again, and the earlier dt must still work.
    LPFSolver large(maximum);
    expect(large.solve(1, 1).error_ == SignalError::none, "large configuration accepts dt 1");
    const float saved = large.get_state();
    for (int repeat = 0; repeat != 2; ++repeat) {
        expect(large.solve(1, maximum).error_ == SignalError::numerical_failure
            && bits(large.get_state()) == bits(saved), "repeated overflowing dt rejected again");
    }
    float previous = saved;
    const float expected = model_step(maximum, previous, 1, 1);
    const auto resumed = large.solve(1, 1);
    expect(resumed.error_ == SignalError::none && bits(resumed.value_) == bits(expected), "earlier dt resumes");

    // Error twin: the solver reports what the standalone complete check reports for the same
    // configuration, input, state and dt; on success it gives the spec formula's bits, otherwise
    // NaN and no state change. dt = maximum appears twice in a row to repeat a rejected dt.
    for (float time_constant : {0.0f, 0.0057f, maximum}) {
        LPFSolver filter(time_constant);
        for (float state : {0.0f, 1.0f, -maximum, maximum}) {
            for (float raw : {0.0f, 1.5f, -maximum, maximum, nan, infinity}) {
                for (float dt : {0.0013f, maximum, maximum, 1.0f, Float::denorm_min(), 0.0f, -1.0f, nan, infinity}) {
                    expect(filter.set_state(state) == SignalError::none, "grid seed");
                    const auto error = ctl::signal::lpf::check::validate_step(time_constant, raw, state, dt);
                    const auto result = filter.solve(raw, dt);
                    expect(result.error_ == error, "solver error equals standalone check");
                    if (error == SignalError::none) {
                        float model = state;
                        model_step(time_constant, model, raw, dt);
                        expect(bits(result.value_) == bits(model) && bits(filter.get_state()) == bits(model),
                               "accepted grid step follows the spec formula");
                    } else {
                        expect(std::isnan(result.value_) && bits(filter.get_state()) == bits(state),
                               "rejected grid step keeps state");
                    }
                }
            }
        }
    }
    std::puts("kept weights and error twin completed");
}

int main(int argc, char **argv) {
    if (argc != 3) { return 2; }
    golden(argv[1]);
    golden(argv[2]);
    properties();
    coefficients();
    return failures ? 1 : 0;
}
