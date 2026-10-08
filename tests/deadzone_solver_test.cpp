#include <signal/deadzone/solver/deadzone_solver.hpp>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

using Solver = ctl::signal::deadzone::Solver;
using ctl::signal::SignalError;
namespace check = ctl::signal::deadzone::check;

int failures = 0;
void expect(bool condition, const char *message) {
    if (!condition) { std::printf("FAIL %s\n", message); ++failures; }
}
void golden(const char *path) {
    std::ifstream input(path);
    expect(input.good(), "golden input opens");
    float range = 0;
    bool soft = true;
    double tolerance = -1;
    std::vector<std::string> rows;
    std::string line;
    while (std::getline(input, line)) {
        if (line.rfind("# params: ", 0) == 0) {
            std::istringstream parameters(line.substr(10));
            std::string parameter;
            while (parameters >> parameter) {
                const auto split = parameter.find('=');
                if (parameter.substr(0, split) == "range") { range = std::stof(parameter.substr(split + 1)); }
                else if (parameter.substr(0, split) == "soft") { soft = std::stof(parameter.substr(split + 1)) != 0; }
            }
        }
        else if (line.rfind("# tol: ", 0) == 0) { tolerance = std::stod(line.substr(7)); }
        else if (!line.empty() && line[0] != '#') { rows.push_back(line); }
    }
    expect(tolerance >= 0 && !rows.empty(), "golden metadata");
    const Solver solver(range, soft);
    for (const auto &row : rows) {
        std::istringstream values(row);
        float value_error;
        double expected;
        values >> value_error >> expected;
        expect(!values.fail(), "golden row");
        const auto result = solver.solve(value_error);
        expect(result.error_ == SignalError::none, "golden success");
        // Expected values and tolerances come exclusively from committed CSVs.
        expect(std::fabs(static_cast<double>(result.value_) - expected) <= tolerance, "golden value");
    }
    std::printf("golden: %s, %zu rows\n", path, rows.size());
}

void properties() {
    using Float = std::numeric_limits<float>;
    const float nan = Float::quiet_NaN(), infinity = Float::infinity(), maximum = Float::max();
    ctl::signal::deadzone::Result empty;
    expect(std::isnan(empty.value_) && empty.error_ == SignalError::numerical_failure, "default result unavailable");
    const Solver default_solver;
    for (float value : {-maximum, -1.0f, -0.0f, 0.0f, 1.0f, maximum}) {
        // Disabled Deadzone is the exact identity map, including signed zero.
        const auto result = default_solver.solve(value);
        expect(result.error_ == SignalError::none && result.value_ == value
            && std::signbit(result.value_) == std::signbit(value), "default solver identity");
    }
    for (float range : {-maximum, -1.0f, -Float::denorm_min(), -0.0f, 0.0f}) {
        expect(check::validate_configuration(range) == SignalError::none, "finite nonpositive range valid");
        for (bool soft : {false, true}) {
            const Solver solver(range, soft);
            expect(solver.configuration_error() == SignalError::none, "nonpositive range configuration");
            for (float value : {-maximum, -0.0f, 0.0f, Float::denorm_min(), maximum}) {
                const auto result = solver.solve(value);
                expect(result.error_ == SignalError::none && result.value_ == value
                    && std::signbit(result.value_) == std::signbit(value), "nonpositive range identity");
            }
        }
    }
    for (float range : {Float::denorm_min(), Float::min(), 0.5f, maximum}) {
        for (bool soft : {false, true}) {
            const Solver solver(range, soft);
            for (float value : {-maximum, -1.0f, -0.5f, -0.25f, -Float::denorm_min(),
                                -0.0f, 0.0f, Float::denorm_min(), 0.25f, 0.5f, 1.0f, maximum}) {
                const auto result = solver.solve(value);
                expect(result.error_ == SignalError::none && std::isfinite(result.value_), "finite extrema accepted");
                expect(std::fabs(result.value_) <= std::fabs(value), "deadzone never amplifies");
                expect(result.value_ == 0 || std::signbit(result.value_) == std::signbit(value), "deadzone never crosses zero");
                // No history: repeating a prescribed input gives the same output.
                const auto repeated = solver.solve(value);
                expect(repeated.value_ == result.value_ && repeated.error_ == result.error_, "stateless repeatability");
            }
            for (float boundary : {-range, range}) {
                // |e|==range uses the outside identity branch in both modes.
                const auto result = solver.solve(boundary);
                expect(result.error_ == SignalError::none && result.value_ == boundary, "boundary identity");
            }
        }
    }
    const Solver valid(0.5f);
    for (float invalid : {nan, infinity, -infinity}) {
        const auto result = valid.solve(invalid);
        expect(result.error_ == SignalError::invalid_input && std::isnan(result.value_), "input fault is visible");
        expect(check::validate_step(0.5f, invalid) == SignalError::invalid_input, "standalone input classification");
        const Solver broken(invalid);
        expect(broken.configuration_error() == SignalError::invalid_configuration, "nonfinite configuration refused");
        const auto fault = broken.solve(nan);
        expect(fault.error_ == SignalError::invalid_configuration && std::isnan(fault.value_), "configuration precedes input");
        expect(check::validate_step(invalid, nan) == SignalError::invalid_configuration, "standalone configuration priority");
    }
    const Solver fresh(0.5f);
    for (float value : {-1.0f, -0.25f, 0.25f, 1.0f}) {
        const auto recovered = valid.solve(value), control = fresh.solve(value);
        expect(recovered.error_ == SignalError::none && recovered.value_ == control.value_, "invalid calls cannot affect later requests");
    }
    ctl::signal::deadzone::Deadzone raw(-1);
    expect(raw.get_range() == -1, "immutable raw configuration readable");
}

int main(int argc, char **argv) {
    if (argc != 4) { return 2; }
    for (int i = 1; i < argc; ++i) { golden(argv[i]); }
    properties();
    return failures ? 1 : 0;
}
