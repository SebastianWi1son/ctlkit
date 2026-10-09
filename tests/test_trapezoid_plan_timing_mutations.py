"""Shared planning arithmetic classification and wrapper defects."""
from check_mutation_support import verify_suite

SOURCE = 'planning/trapezoid/solver/check/plan_numerics.hpp'
CORE = 'planning/trapezoid/core/plan/profile_construction.cpp'
NUMERICS = 'planning/trapezoid/core/math/numerics.hpp'
MUTATIONS = [
    ('result reversed', SOURCE, 'solution.numerics_valid_ ? SolverError::none : SolverError::numerical_failure',
     'solution.numerics_valid_ ? SolverError::numerical_failure : SolverError::none'),
    ('result ignored', SOURCE, 'solution.numerics_valid_ ? SolverError::none : SolverError::numerical_failure',
     '(static_cast<void>(solution), SolverError::none)'),
    ('rate lost', SOURCE, 'start, target, rate_initial, constraints', 'start, target, 0.0f * rate_initial, constraints'),
    ('target lost', SOURCE, 'start, target, rate_initial, constraints', 'start, start + 0.0f * target, rate_initial, constraints'),
    ('error category', SOURCE, 'solution.numerics_valid_ ? SolverError::none : SolverError::numerical_failure',
     'solution.numerics_valid_ ? SolverError::none : SolverError::invalid_target'),
    ('stationary path', CORE, 'value_start == value_target && rate_initial == 0.0f',
     '(static_cast<void>(value_target), false)'),
    ('moving same target', CORE, 'value_start == value_target && rate_initial == 0.0f', 'value_start == value_target'),
    ('residual underflow rejected', NUMERICS, 'least_bit_exponent(first) + least_bit_exponent(second) < -149',
     'least_bit_exponent(first) + least_bit_exponent(second) < -1000'),
    ('total overflow rejected', CORE, '!std::isfinite(duration_total)', 'std::isnan(duration_total)'),
]

if __name__ == '__main__':
    verify_suite('plan_timing', [SOURCE,
                 CORE, NUMERICS, 'planning/trapezoid/core/evaluate/phase_reference.cpp'],
                 ['tests/trapezoid_plan_timing_test.cpp'],
                 ['planning/trapezoid/solver/check/plan_numerics.hpp', NUMERICS], MUTATIONS, [SOURCE],
                 'Trapezoid checks require finite-value checks')
