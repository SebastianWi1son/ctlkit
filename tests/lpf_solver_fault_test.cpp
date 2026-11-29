#include <signal/lpf/solver/lpf_solver.hpp>
#include <cmath>

int main() {
    using ctl::signal::SignalError;
    ctl::signal::lpf::Solver solver(1);
    if (solver.set_state(0.5f) != SignalError::none) { return 2; }
    // The harness prescribes a nonfinite filter step; no numerical expectation is derived from it.
    const auto result = solver.solve(2, 0.125f);
    return result.error_ == SignalError::numerical_failure && std::isnan(result.value_)
        && solver.get_state() == 0.5f ? 0 : 1;
}
