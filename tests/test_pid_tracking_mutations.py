#!/usr/bin/env python3
"""Runtime-detected tracking defects through the public PID interface."""
from check_mutation_support import verify_suite
I='pid/core/terms/integral.hpp'; K='pid/solver/check/input.hpp'
P='pid/core/pid.cpp'; E='pid/core/kernel_impl.hpp'; S='pid/solver/pid_solver.cpp'
MUTATIONS=[
('tracking mode ignored',E,'tracking = input.tracking_;','tracking = false;'),
('tracking output not sampled',K,'ports->tracking_ ? ports->tracking_output_ : 0.0f','ports->tracking_ ? 0.0f : 0.0f'),
('nonfinite tracking not rejected',K,'input.tracking_ && !std::isfinite(input.tracking_output_)','false'),
('tracking balance reversed',I,'input.tracking_output_ - non_integral','input.tracking_output_ + non_integral'),
('tracking integral limit omitted',I,'clamp_if<Features::integral_limit>(candidate, configuration.limits_.i_range_) != candidate','false'),
('tracking output limit omitted',I,'clamp_if<Features::output_limit>(input.tracking_output_, configuration.limits_.out_range_)\n            != input.tracking_output_','false'),
('nonfinite balance accepted',I,'if (!std::isfinite(candidate)) { return CoreError::numerical_failure; }','if (false) { return CoreError::numerical_failure; }'),
('tracking error misclassified',S,'if (error_step == CoreError::tracking_unreachable)', 'if (false)'),
('separation memory discarded',E,'integral.is_frozen_ = previous.integral_frozen_;','integral.is_frozen_ = false;'),
('tracking reports separation frozen',E,'!tracking && integral.is_frozen_', 'integral.is_frozen_'),
('tracking observation omitted',E,'status.tracking_ = tracking;','status.tracking_ = false;'),
('tracking flag not delivered',S,'step_status.i_blocked_, step_status.tracking_', 'step_status.i_blocked_, false'),
]
if __name__=='__main__':
    verify_suite('pid_tracking',[I,K,P,E,S],['tests/pid_tracking_test.cpp'],[],MUTATIONS,[],
                 'ctlkit predicates require finite-value checks')
