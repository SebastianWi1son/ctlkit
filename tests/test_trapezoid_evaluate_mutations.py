"""Validate elapsed/reference defects, standalone header and rejected math modes."""

from check_mutation_support import verify_suite

SOURCE = 'planning/trapezoid/solver/check/evaluate.hpp'
MUTATIONS = (
    ("elapsed finite", "!std::isfinite(elapsed)", "false"),
    ("negative elapsed", "elapsed < 0.0f", "false"),
    ("zero elapsed", "elapsed < 0.0f", "elapsed <= 0.0f"),
    ("elapsed error",
     "if (!std::isfinite(elapsed) || elapsed < 0.0f) { return SolverError::numerical_failure;",
     "if (!std::isfinite(elapsed) || elapsed < 0.0f) { return SolverError::invalid_dt;"),
    ("reference value finite", "!std::isfinite(reference.value_)", "false"),
    ("reference rate finite", "!std::isfinite(reference.rate_)", "false"),
    ("reference accel finite", "!std::isfinite(reference.accel_)", "false"),
    ("reference error",
     "|| !std::isfinite(reference.accel_)) { return SolverError::numerical_failure;",
     "|| !std::isfinite(reference.accel_)) { return SolverError::invalid_initial_state;"),
)


MUTATIONS = [(name, SOURCE, before, after) for name, before, after in MUTATIONS]

if __name__ == "__main__":
    verify_suite('trapezoid_evaluate', ['planning/trapezoid/solver/check/evaluate.hpp'], ['tests/trapezoid_evaluate_test.cpp'], ['planning/trapezoid/solver/check/evaluate.hpp'],
                 MUTATIONS, ['planning/trapezoid/solver/check/evaluate.hpp'], "Trapezoid checks require finite-value checks")
