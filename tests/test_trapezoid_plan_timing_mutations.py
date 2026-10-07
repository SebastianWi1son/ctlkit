"""Planning-time classification defects; expected categories are analytic."""
from check_mutation_support import verify_suite

SOURCE = 'planning/models/trapezoid/solver/check/plan_timing.cpp'
MUTATIONS = [
    ('stationary path', SOURCE, 'span_target == 0.0f && rate_initial == 0.0f', 'false'),
    ('moving same target', SOURCE, 'span_target == 0.0f && rate_initial == 0.0f', 'span_target == 0.0f'),
    ('stop direction', SOURCE, 'span_target >= span_stop', 'span_target < span_stop'),
    ('directed initial rate', SOURCE, 'rate_initial * direction', 'rate_initial'),
    ('peak span addition', SOURCE, 'span_directed + span_initial_brake', 'span_directed - span_initial_brake'),
    ('radicand multiplication', SOURCE, 'constraints.max_accel_ * span_peak', 'constraints.max_accel_ / span_peak'),
    ('radicand underflow', SOURCE, 'span_peak != 0.0f && rate_peak_square == 0.0f', 'false'),
    ('zero peak allowed', SOURCE, 'rate_peak_square < 0.0f', 'rate_peak_square <= 0.0f'),
    ('cruise division', SOURCE, 'duration_cruise = math::duration(span_directed - span_full_rate,\n            constraints.max_rate_);', 'duration_cruise = (span_directed - span_full_rate) * constraints.max_rate_;'),
    ('acceleration sign', SOURCE, 'duration_accel < 0.0f', 'false'),
    ('zero acceleration allowed', SOURCE, 'duration_accel < 0.0f', 'duration_accel <= 0.0f'),
    ('brake sign', SOURCE, '-constraints.max_accel_);\n    const float duration_total', 'constraints.max_accel_);\n    const float duration_total'),
    ('total overflow', SOURCE, '!predicates::is_finite(duration_total)', 'std::isnan(duration_total)'),
]

if __name__ == '__main__':
    verify_suite('plan_timing', ['planning/models/trapezoid/solver/check/plan_numerics.cpp', SOURCE],
                 ['tests/trapezoid_plan_timing_test.cpp'],
                 ['planning/models/trapezoid/solver/check/plan_numerics.hpp'], MUTATIONS, [SOURCE],
                 'Trapezoid checks require finite-value checks')
