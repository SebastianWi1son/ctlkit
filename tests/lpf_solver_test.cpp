#include <signal/lpf/solver/lpf_solver.hpp>
#include <cmath>
#include <cstdio>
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

int main(int argc, char **argv) {
    if (argc != 3) { return 2; }
    golden(argv[1]);
    golden(argv[2]);
    properties();
    return failures ? 1 : 0;
}
