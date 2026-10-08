"""Validate elapsed/reference defects, standalone header and rejected math modes."""

from check_mutation_support import verify_suite

SOURCE = 'planning/trapezoid/solver/check/evaluate.hpp'
MUTATIONS = (
    ("elapsed finite", "!predicates::is_finite(elapsed)", "false"),
    ("negative elapsed", "elapsed < 0.0f", "false"),
    ("zero elapsed", "elapsed < 0.0f", "elapsed <= 0.0f"),
    ("elapsed error",
     "if (!predicates::is_finite(elapsed) || elapsed < 0.0f) {\n        return SolverError::numerical_failure;",
     "if (!predicates::is_finite(elapsed) || elapsed < 0.0f) {\n        return SolverError::invalid_dt;"),
    ("reference value finite", "!predicates::is_finite(reference.value_)", "false"),
    ("reference rate finite", "!predicates::is_finite(reference.rate_)", "false"),
    ("reference accel finite", "!predicates::is_finite(reference.accel_)", "false"),
    ("reference error",
     "|| !predicates::is_finite(reference.accel_)) {\n        return SolverError::numerical_failure;",
     "|| !predicates::is_finite(reference.accel_)) {\n        return SolverError::invalid_initial_state;"),
)


MUTATIONS = [(name, SOURCE, before, after) for name, before, after in MUTATIONS]

if __name__ == "__main__":
    verify_suite('trapezoid_evaluate', ['planning/trapezoid/solver/check/evaluate.hpp'], ['tests/trapezoid_evaluate_test.cpp'], ['planning/trapezoid/solver/check/evaluate.hpp'],
                 MUTATIONS, ['planning/trapezoid/solver/check/evaluate.hpp'], "Trapezoid checks require finite-value checks")
