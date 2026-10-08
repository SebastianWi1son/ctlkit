#include <planning/smooth_planner/solver/smooth_planner_solver.hpp>
#include <cmath>

int main() {
    namespace sm = ctl::planning::smooth_planner;
    using Error = ctl::signal::SignalError;
    const sm::State seed{0.5f, -0.25f, 1.0f};
    sm::Solver solver(1, 1);
    if (solver.set_state(seed) != Error::none) { return 2; }
    // The harness prescribes a nonfinite core output or one poisoned stage;
    // no numerical expectation is derived from that core implementation.
    const auto result = solver.solve(2, 0.125f);
    const auto state = solver.get_state();
    return result.error_ == Error::numerical_failure && std::isnan(result.value_)
        && state.ramp_ == seed.ramp_ && state.filter_first_ == seed.filter_first_
        && state.filter_second_ == seed.filter_second_ ? 0 : 1;
}
