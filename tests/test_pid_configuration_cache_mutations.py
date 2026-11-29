#!/usr/bin/env python3
"""Compiled configuration-cache defects must fail the solver lifecycle tests.

The cache replaces per-call validation; every point that changes the configuration must refresh it,
and every gated entry must still read it.
"""
from check_mutation_support import verify_suite
S='pid/solver/pid_solver.cpp'; H='pid/solver/pid_solver.hpp'
MUTATIONS=[
('construction skips validation',S,'configuration_error_(check_configuration(configuration, period_policy))',
 'configuration_error_(Error::none)'),
('period policy not part of cache',S,'    return check::validate_period_policy(period_policy);\n}',
 '    static_cast<void>(period_policy);\n    return Error::none;\n}'),
('gain change leaves stale cache',S,'configuration_.gains_ = gains;\n    configuration_error_ = check_configuration(configuration_, period_policy_);',
 'configuration_.gains_ = gains;'),
('gain change revalidates gains only',S,'configuration_.gains_ = gains;\n    configuration_error_ = check_configuration(configuration_, period_policy_);',
 'configuration_.gains_ = gains;\n    configuration_error_ = Error::none;'),
('restore leaves stale cache',S,'configuration_ = snapshot.configuration_;\n    configuration_error_ = check_configuration(configuration_, period_policy_);',
 'configuration_ = snapshot.configuration_;'),
('solve ignores cached error',S,'if (error_configuration != Error::none) {','if (false && error_configuration != Error::none) {'),
('observer reports no error',H,'{ return configuration_error_; }','{ return Error::none; }'),
]
if __name__=='__main__':
    verify_suite('pid_configuration_cache',['pid/core/pid.cpp',S,H],['tests/pid_solver_test.cpp'],
                 [H],MUTATIONS,[],'')
