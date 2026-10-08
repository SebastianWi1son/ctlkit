"""Compile profile-check defects; only runtime rejection counts as detection."""

from check_mutation_support import verify_suite

SOURCE = 'planning/trapezoid/solver/check/profile.hpp'
MUTATIONS = (
    ("target finite", "!predicates::is_finite(profile.target_)", "false"),
    ("phase value finite", "!predicates::is_finite(start.value_)", "false"),
    ("phase rate finite", "!predicates::is_finite(start.rate_)", "false"),
    ("phase accel finite", "!predicates::is_finite(start.accel_)", "false"),
    ("negative phase duration", "phase.duration_ < 0.0f", "false"),
    ("zero phase duration", "phase.duration_ < 0.0f", "phase.duration_ <= 0.0f"),
    ("zero total duration", "profile.duration_ < 0.0f", "profile.duration_ <= 0.0f"),
    ("duration accumulation", "duration_sum += phase.duration_;", "duration_sum = phase.duration_;"),
    ("duration addition order", "duration_sum += phase.duration_;",
     "duration_sum = (profile.phase_[1].duration_ + profile.phase_[2].duration_) + profile.phase_[0].duration_;"),
    ("duration mismatch", "duration_sum != profile.duration_", "duration_sum == profile.duration_"),
    ("phase selection", "const auto &start = phase.phase_start_;", "const auto &start = profile.phase_[0].phase_start_;"),
    ("first error", "return SolverError::numerical_failure;\n    }\n\n    float duration_sum", "return SolverError::invalid_target;\n    }\n\n    float duration_sum"),
)


MUTATIONS = [(name, SOURCE, before, after) for name, before, after in MUTATIONS]

if __name__ == "__main__":
    verify_suite('trapezoid_profile', ['planning/trapezoid/solver/check/profile.hpp'], ['tests/trapezoid_profile_test.cpp'], ['planning/trapezoid/solver/check/profile.hpp'],
                 MUTATIONS, ['planning/trapezoid/solver/check/profile.hpp'], "Trapezoid checks require finite-value checks")
