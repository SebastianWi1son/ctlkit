#!/usr/bin/env python3
"""Each diagnostic defect must compile and fail independent golden/property tests."""
from check_mutation_support import ROOT, verify_suite

P = 'pid/core/pid.cpp'
I = 'pid/core/terms/integral.hpp'
S = 'pid/solver/pid_solver.cpp'
D = 'pid/core/contracts/step.hpp'
MUTATIONS = [
    ('request confused with limited output', P,
     'diagnostics->output_requested_ = output_requested;', 'diagnostics->output_requested_ = output;'),
    ('limited output confused with request', P,
     'diagnostics->output_limited_ = output;', 'diagnostics->output_limited_ = output_requested;'),
    ('feedback correction confused with final integral', I,
     'diagnostics->integral_feedback_ = correction;', 'diagnostics->integral_feedback_ = integral_next;'),
    ('feedback clamp hidden', I,
     'diagnostics->feedback_saturated_ = integral_next != candidate;', 'diagnostics->feedback_saturated_ = false;'),
    ('next integral confused with current contribution', P,
     'diagnostics->integral_next_ = integral_next;', 'diagnostics->integral_next_ = integral.value_;'),
    ('used period reports request', S,
     '    status_ = {\n        step_status.out_saturated_',
     '    if (diagnostics != nullptr) { diagnostics->dt_used_ = dt; }\n    status_ = {\n        step_status.out_saturated_'),
    ('core accepted diagnostics omitted', P,
     'candidate.observation_, candidate.status_, &diagnostics);',
     'candidate.observation_, candidate.status_, nullptr);'),
    ('partial failed diagnostics leaked', P,
     'if (candidate.error_ != CoreError::none) { diagnostics = {}; }', ''),
    ('solver partial failed diagnostics leaked', S,
     'if (error_step != CoreError::none && diagnostics != nullptr) { *diagnostics = {}; }', ''),
    ('solver diagnostics not passed to kernel', S,
     '                                         step_status, diagnostics);',
     '                                         step_status, nullptr);'),
    ('solver early failure leaves old diagnostics', S,
     '    diagnostics = {};', '    (void)diagnostics;'),
    ('core early failure leaves old diagnostics', P,
     '    diagnostics = {};', '    (void)diagnostics;'),
    ('tracking invents automatic request', P,
     'if (diagnostics != nullptr) { diagnostics->integral_feedback_ = 0.0f; }',
     'if (diagnostics != nullptr) { diagnostics->integral_feedback_ = 0.0f; diagnostics->output_requested_ = output; }'),
    ('diagnostic call advances two ticks', S,
     'return solve_tick(command, measure, dt, ports, &diagnostics);',
     '(void)solve_tick(command, measure, dt, ports, nullptr);\n    return solve_tick(command, measure, dt, ports, &diagnostics);'),
]
if __name__ == '__main__':
    verify_suite('pid_diagnostics', [P, I, S, D], ['tests/pid_diagnostics_test.cpp'],
                 [D, 'pid/core/pid.hpp', 'pid/core/kernel.hpp', 'pid/solver/pid_solver.hpp'], MUTATIONS, [],
                 'ctlkit predicates require finite-value checks',
                 sorted(str(path) for path in (ROOT / 'tests/golden/pid_snapshot').glob('*.csv')))
