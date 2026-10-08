"""Validate input-check defects, standalone headers and rejected math modes."""

from check_mutation_support import verify_suite

CONFIGURATION = "planning/trapezoid/solver/check/configuration.hpp"
INPUT = "planning/trapezoid/solver/check/input.hpp"
MUTATIONS = (
    ("rate finite", CONFIGURATION, "!predicates::is_finite(constraints.max_rate_)", "false"),
    ("accel finite", CONFIGURATION, "!predicates::is_finite(constraints.max_accel_)", "false"),
    ("rate positive", CONFIGURATION, "constraints.max_rate_ <= 0.0f", "false"),
    ("accel positive", CONFIGURATION, "constraints.max_accel_ <= 0.0f", "false"),
    ("rate zero", CONFIGURATION, "constraints.max_rate_ <= 0.0f", "constraints.max_rate_ < 0.0f"),
    ("accel zero", CONFIGURATION, "constraints.max_accel_ <= 0.0f", "constraints.max_accel_ < 0.0f"),
    ("configuration error", CONFIGURATION, "return SolverError::invalid_constraints;", "return SolverError::none;"),
    ("value finite", INPUT, "!predicates::is_finite(value)", "(static_cast<void>(value), false)"),
    ("initial rate finite", INPUT, "!predicates::is_finite(rate)", "false"),
    ("initial rate limit", INPUT, "std::fabs(rate) > constraints.max_rate_", "(static_cast<void>(constraints), false)"),
    ("inclusive rate limit", INPUT, "std::fabs(rate) > constraints.max_rate_", "std::fabs(rate) >= constraints.max_rate_"),
    ("negative rate limit", INPUT, "std::fabs(rate) > constraints.max_rate_", "rate > constraints.max_rate_"),
    ("initial error", INPUT, "return SolverError::invalid_initial_state;", "return SolverError::invalid_target;"),
    ("target finite", INPUT, "!predicates::is_finite(target)", "(static_cast<void>(target), false)"),
    ("dt finite", INPUT, "!predicates::is_finite(dt)", "false"),
    ("dt positive", INPUT, "dt <= 0.0f", "false"),
    ("dt zero", INPUT, "dt <= 0.0f", "dt < 0.0f"),
)


if __name__ == "__main__":
    verify_suite('trapezoid_checks', ['planning/trapezoid/solver/check/configuration.hpp', 'planning/trapezoid/solver/check/input.hpp'], ['tests/trapezoid_checks_test.cpp'], ['planning/trapezoid/solver/check/configuration.hpp', 'planning/trapezoid/solver/check/input.hpp', 'planning/trapezoid/solver/contracts/error.hpp'],
                 MUTATIONS, ['planning/trapezoid/solver/check/configuration.hpp', 'planning/trapezoid/solver/check/input.hpp'], "Trapezoid checks require finite-value checks")
