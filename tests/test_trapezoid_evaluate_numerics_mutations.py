"""Single-query selection and representability defects."""
from check_mutation_support import verify_suite

SOURCE = 'planning/models/trapezoid/solver/check/evaluate_numerics.cpp'
MUTATIONS = [
    ('elapsed validation', SOURCE, 'validate_elapsed(elapsed) != SolverError::none\n        ||', 'false\n        ||'),
    ('value overflow guard', SOURCE, '!predicates::is_finite(value_final)', 'std::isnan(value_final)'),
    ('rate overflow guard', SOURCE, '!predicates::is_finite(rate_final)', 'std::isnan(rate_final)'),
    ('value addition', SOURCE, 'reference.value_ + span_total', 'reference.value_ - span_total'),
    ('rate addition', SOURCE, 'reference.rate_ + rate_change', 'reference.rate_ - rate_change'),
    ('zero acceleration time square', SOURCE, 'rate_half_change * elapsed', 'accel_half * (elapsed * elapsed)'),
    ('terminal hold', SOURCE, 'elapsed >= profile.duration_', 'false'),
    ('phase boundary', SOURCE, 'elapsed < phase.duration_', 'elapsed <= phase.duration_'),
    ('phase subtraction', SOURCE, 'elapsed -= phase.duration_;', 'elapsed += phase.duration_;'),
    ('phase count', SOURCE, 'index < 2', 'index < 1'),
    ('last phase', SOURCE, 'profile.phase_[2], elapsed', 'profile.phase_[0], elapsed'),
]

if __name__ == '__main__':
    verify_suite('evaluate_numerics', ['planning/models/trapezoid/solver/check/evaluate.cpp',
                 'planning/models/trapezoid/solver/check/profile.cpp', SOURCE],
                 ['tests/trapezoid_evaluate_numerics_test.cpp'],
                 ['planning/models/trapezoid/solver/check/evaluate_numerics.hpp'], MUTATIONS, [SOURCE],
                 'Trapezoid checks require finite-value checks')
