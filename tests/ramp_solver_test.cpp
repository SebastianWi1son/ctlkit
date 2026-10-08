#include <signal/ramp/solver/ramp_solver.hpp>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

using RampSolver = ctl::signal::ramp::Solver;
using RampResult = ctl::signal::ramp::Result;
using ctl::signal::SignalError;

int failures = 0;
void expect(bool condition, const char *message) {
    if (!condition) { std::printf("FAIL %s\n", message); ++failures; }
}
void golden(const char *path) {
    std::ifstream input(path);
    expect(input.good(), "golden input opens");
    float rate_max = 0;
    double tolerance = -1;
    std::vector<std::string> rows;
    std::string line;
    while (std::getline(input, line)) {
        if (line.rfind("# params: max_rate=", 0) == 0) { rate_max = std::stof(line.substr(std::string("# params: max_rate=").size())); }
        else if (line.rfind("# tol: ", 0) == 0) { tolerance = std::stod(line.substr(7)); }
        else if (!line.empty() && line[0] != '#') { rows.push_back(line); }
    }
    expect(tolerance >= 0 && !rows.empty(), "golden metadata");
    RampSolver filter(rate_max);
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

    RampResult empty;
    expect(empty.error_ != SignalError::none && std::isnan(empty.value_), "default result is unavailable");

    RampSolver filter(1.0f);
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

    RampSolver baseline = filter;
    rejected(nan, 1, SignalError::invalid_input);
    const auto recovered = filter.solve(3, 1);
    const auto control = baseline.solve(3, 1);
    // Equal histories and equal independent inputs must produce equal state.
    expect(recovered.error_ == SignalError::none && recovered.value_ == control.value_, "recovery equals skipped-fault history");

    RampSolver large(maximum);
    expect(large.set_state(1) == SignalError::none, "large configuration seed");
    const auto failed = large.solve(1, maximum);
    // maximum * maximum necessarily exceeds the binary32 finite range.
    expect(failed.error_ == SignalError::numerical_failure && std::isnan(failed.value_), "step overflow reported");
    expect(large.get_state() == 1, "numerical failure preserves state");

    for (float config : {-1.0f, nan, infinity, -infinity}) {
        RampSolver invalid(config);
        expect(invalid.configuration_error() == SignalError::invalid_configuration, "configuration error observable");
        const auto result = invalid.solve(nan, 0);
        expect(result.error_ == SignalError::invalid_configuration && std::isnan(result.value_), "configuration has priority");
        expect(invalid.set_state(1) == SignalError::invalid_configuration, "invalid configuration refuses injection");
        invalid.reset();
        expect(invalid.configuration_error() == SignalError::invalid_configuration, "reset preserves configuration fault");
    }
    RampSolver zero(-0.0f);
    expect(zero.configuration_error() == SignalError::none, "negative zero is valid");
    RampSolver tiny(Float::denorm_min());
    expect(tiny.configuration_error() == SignalError::none, "positive subnormal configuration is valid");

    RampSolver frozen(0.0f);
    expect(frozen.set_state(2.0f) == SignalError::none, "zero-rate seed");
    // For rate zero, both bounds equal the injected state exactly.
    for (float command : {-maximum, 0.0f, maximum}) {
        const auto value = frozen.solve(command, maximum);
        expect(value.error_ == SignalError::none && value.value_ == 2.0f,
               "zero rate freezes injected state");
    }
    RampSolver branch(maximum);
    expect(branch.set_state(-maximum) == SignalError::none, "branch seed");
    const auto unused_lower = branch.solve(1.0f, 1.0f);
    // upper = -maximum + maximum = 0; the lower bound is not evaluated.
    expect(unused_lower.error_ == SignalError::none && unused_lower.value_ == 0.0f,
           "unused lower overflow does not reject");
    expect(branch.set_state(-maximum) == SignalError::none, "branch reseed");
    const auto equality = branch.solve(0.0f, 1.0f);
    // Equality does evaluate lower = -maximum - maximum, which overflows.
    expect(equality.error_ == SignalError::numerical_failure && std::isnan(equality.value_),
           "upper equality checks lower overflow");
    expect(branch.get_state() == -maximum, "overflow rejection preserves state");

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
