#pragma once

namespace ctl::planning::trapezoid {

enum class SolverError {
    none,
    invalid_constraints,
    not_initialized,
    invalid_initial_state,
    invalid_target,
    invalid_dt,
    numerical_failure,
};

} // namespace ctl::planning::trapezoid
