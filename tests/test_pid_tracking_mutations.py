#!/usr/bin/env python3
"""Runtime-detected tracking defects through the public PID interface."""
from check_mutation_support import verify_suite
I='pid/core/terms/integral.hpp'; K='pid/solver/check/input.hpp'
P='pid/core/pid.cpp'; S='pid/solver/pid_solver.cpp'
MUTATIONS=[
('tracking mode ignored',P,'if (input.tracking_) {','if (false) {'),
('tracking output not sampled',K,'input.tracking_output_ = ports->tracking_output_;','input.tracking_output_ = 0.0f;'),
('nonfinite tracking not rejected',K,'input.tracking_ && !std::isfinite(input.tracking_output_)','false'),
('tracking balance reversed',I,'input.tracking_output_ - non_integral','input.tracking_output_ + non_integral'),
('tracking integral limit omitted',I,'detail::clamp_value(candidate, configuration.limits_.i_range_) != candidate','false'),
('tracking output limit omitted',I,'detail::clamp_value(input.tracking_output_, configuration.limits_.out_range_) != input.tracking_output_','false'),
('nonfinite balance accepted',I,'if (!std::isfinite(candidate)) { return CoreError::numerical_failure; }','if (false) { return CoreError::numerical_failure; }'),
('tracking error misclassified',S,'if (candidate.error_ == CoreError::tracking_unreachable)', 'if (false)'),
('separation memory discarded',P,'integral.is_frozen_ = previous.integral_frozen_;','integral.is_frozen_ = false;'),
('tracking reports separation frozen',P,'!input.tracking_ && integral.is_frozen_', 'integral.is_frozen_'),
('tracking observation omitted',P,'candidate.status_.tracking_ = input.tracking_;','candidate.status_.tracking_ = false;'),
('tracking flag not delivered',S,'candidate.status_.i_blocked_, candidate.status_.tracking_', 'candidate.status_.i_blocked_, false'),
]
if __name__=='__main__':
    verify_suite('pid_tracking',[I,K,P,S],['tests/pid_tracking_test.cpp'],[],MUTATIONS,[],
                 'ctlkit predicates require finite-value checks')
