#!/usr/bin/env python3
"""Compile defects; require independent PID properties and Fraction CSVs to fail."""
from check_mutation_support import ROOT, verify_suite
C='pid/core/contracts/configuration.hpp'
K='pid/solver/check/configuration.hpp'
I='pid/core/terms/integral.hpp'
P='pid/core/pid.cpp'
S='pid/solver/pid_solver.cpp'
SOURCES=[C,K,I,P,S]
MUTATIONS=[
('negative time constant accepted',K,'&& tunings.back_calculation_Tt_ >= 0.0f','&& true'),
('nonfinite time constant accepted',K,'&& std::isfinite(tunings.back_calculation_Tt_)','&& true'),
('disabled feedback still runs',I,'time_constant <= 0.0f || output == output_requested','output == output_requested'),
('feedback reversed',I,'const float difference = output - output_requested;', 'const float difference = output_requested - output;'),
('instant feedback instead of finite time',I,'const float alpha = input.dt_ / denominator;', 'const float alpha = denominator / denominator;'),
('correction not committed',P,'candidate.history_ = {integral_next, error,', 'candidate.history_ = {(static_cast<void>(integral_next), integral.value_), error,'),
('invalid feedback allowed',I,'if (!std::isfinite(difference) || !std::isfinite(denominator) || !std::isfinite(alpha)\n        || !std::isfinite(correction) || !std::isfinite(candidate))', 'if (false)'),
]
GOLDEN=[
('wrong time coefficient',I,'const float alpha = input.dt_ / denominator;', 'const float alpha = input.dt_ / (2.0f * denominator);'),
('next integral displayed as current contribution',P,'error, term_proportional, term_derivative, integral.value_, output, input.feedforward_', 'error, term_proportional, term_derivative, integral_next, output, input.feedforward_'),
('corrected integral not clamped',I,'integral_next = detail::clamp_value(candidate, configuration.limits_.i_range_);', 'integral_next = candidate;'),
]
if __name__=='__main__':
    verify_suite('pid_back_calculation',SOURCES,['tests/pid_back_calculation_test.cpp'],[],MUTATIONS,[],
                 'ctlkit predicates require finite-value checks')
    verify_suite('pid_back_calculation_golden',SOURCES+[
        'planning/trapezoid/core/trapezoid.cpp','planning/trapezoid/core/plan/profile_construction.cpp',
        'planning/trapezoid/core/evaluate/phase_reference.cpp'],['tests/golden_test.cpp'],[],GOLDEN,[],
        'ctlkit predicates require finite-value checks', sorted(str(p) for p in (ROOT/'tests/golden').glob('pid_back_calculation_*.csv')))
