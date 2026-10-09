"""Single-query selection and representability defects."""
from check_mutation_support import verify_suite

SOURCE = 'planning/trapezoid/solver/check/evaluate_numerics.cpp'
MATH = 'planning/trapezoid/core/math/numerics.hpp'
MUTATIONS = [
    ('elapsed validation', SOURCE, 'validate_elapsed(elapsed) != SolverError::none\n        ||', 'false\n        ||'),
    ('value overflow guard', SOURCE, '!std::isfinite(value_final)', 'std::isnan(value_final)'),
    ('rate overflow guard', SOURCE, '!std::isfinite(rate_final)', 'std::isnan(rate_final)'),
    ('value addition', SOURCE, 'reference.value_ + math::span', 'reference.value_ - math::span'),
    ('rate addition', MATH, 'initial_rate + rate_change', 'initial_rate - rate_change'),
    ('zero acceleration time square', MATH, 'rate_half_change * elapsed', '0.5f * accel * (elapsed * elapsed) + 0.0f * rate_half_change'),
    ('terminal hold', SOURCE, 'elapsed >= profile.duration_', 'false'),
    ('phase boundary', SOURCE, 'elapsed < phase.duration_', 'elapsed <= phase.duration_'),
    ('phase subtraction', SOURCE, 'elapsed -= phase.duration_;', 'elapsed += phase.duration_;'),
    ('phase count', SOURCE, 'index < 2', 'index < 1'),
    ('last phase', SOURCE, 'profile.phase_[index], elapsed, output', 'profile.phase_[0], elapsed, output'),
    ('phase output omitted', SOURCE, 'if (output) { *output = elapsed', 'if (false && output) { *output = elapsed'),
    ('stored signed zero lost', SOURCE, 'elapsed == 0.0f ? reference', 'false ? reference'),
    ('terminal output omitted', SOURCE, 'if (output) { *output = {profile.target_', 'if (false && output) { *output = {profile.target_'),
]

if __name__ == '__main__':
    verify_suite('evaluate_numerics', ['planning/trapezoid/solver/check/evaluate.hpp',
                 'planning/trapezoid/solver/check/profile.hpp', SOURCE, MATH],
                 ['tests/trapezoid_evaluate_numerics_test.cpp'],
                 ['planning/trapezoid/solver/check/evaluate_numerics.hpp'], MUTATIONS, [SOURCE],
                 'Trapezoid checks require finite-value checks')
