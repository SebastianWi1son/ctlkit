#!/usr/bin/env python3
"""Compile defects; require independent PID properties and Fraction CSVs to fail."""
from check_mutation_support import ROOT, verify_suite
C='pid/core/contracts/configuration.hpp'
K='pid/solver/check/configuration.hpp'
I='pid/core/terms/integral.hpp'
P='pid/core/pid.cpp'
E='pid/core/kernel_impl.hpp'
S='pid/solver/pid_solver.cpp'
SOURCES=[C,K,I,P,E,S]
MUTATIONS=[
('negative time constant accepted',K,'&& tunings.back_calculation_Tt_ >= 0.0f','&& true'),
('nonfinite time constant accepted',K,'&& std::isfinite(tunings.back_calculation_Tt_)','&& true'),
# With Tt <= 0 the cached factor is zero, so skipping the kernel's Tt guard alone is an equivalent mutant.
('enabled feedback factor missing',E,'? dt / (tunings.back_calculation_Tt_ + dt) : 0.0f;','? 0.0f : 0.0f;'),
('feedback reversed',I,'const float difference = output - output_requested;', 'const float difference = output_requested - output;'),
('instant feedback instead of finite time',E,'? dt / (tunings.back_calculation_Tt_ + dt) : 0.0f;','? 1.0f : 0.0f;'),
('correction not committed',E,'history_next = {integral_next, error,', 'history_next = {(static_cast<void>(integral_next), integral.value_), error,'),
('invalid feedback allowed',I,'if (!std::isfinite(candidate)) { return false; }', 'if (false) { return false; }'),
]
GOLDEN=[
('wrong time coefficient',E,'? dt / (tunings.back_calculation_Tt_ + dt) : 0.0f;','? dt / (2.0f * (tunings.back_calculation_Tt_ + dt)) : 0.0f;'),
('next integral displayed as current contribution',E,'error, term_proportional, term_derivative, integral.value_, output, input.feedforward_', 'error, term_proportional, term_derivative, integral_next, output, input.feedforward_'),
('corrected integral not clamped',I,'integral_next = clamp_if<Features::integral_limit>(candidate, configuration.limits_.i_range_);', 'integral_next = candidate;'),
]
if __name__=='__main__':
    verify_suite('pid_back_calculation',SOURCES,['tests/pid_back_calculation_test.cpp'],[],MUTATIONS,[],
                 'ctlkit predicates require finite-value checks')
    verify_suite('pid_back_calculation_golden',SOURCES+[
        'planning/trapezoid/core/trapezoid.cpp','planning/trapezoid/core/plan/profile_construction.cpp',
        'planning/trapezoid/core/evaluate/phase_reference.cpp'],['tests/golden_test.cpp'],[],GOLDEN,[],
        'ctlkit predicates require finite-value checks', sorted(str(p) for p in (ROOT/'tests/golden').glob('pid_back_calculation_*.csv')))
