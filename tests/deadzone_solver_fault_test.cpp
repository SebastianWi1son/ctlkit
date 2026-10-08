#include <signal/deadzone/solver/deadzone_solver.hpp>
#include <cmath>

// This fixture is compiled only by the mutation harness against a prescribed
// faulty core. The input is independent; no numerical expected value is needed.
int main() {
    const ctl::signal::deadzone::Solver solver(0.5f);
    const auto result = solver.solve(1.0f);
    return result.error_ == ctl::signal::SignalError::numerical_failure
        && std::isnan(result.value_) ? 0 : 1;
}
