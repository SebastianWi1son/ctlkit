#!/usr/bin/env python3
"""Compiled defects in separation history, endpoints and atomic commit."""
from check_mutation_support import verify_suite
C='pid/core/contracts/configuration.hpp'
H='pid/core/contracts/history.hpp'
I='pid/core/terms/integral.hpp'
K='pid/solver/check/configuration.hpp'
P='pid/core/pid.cpp'
S='pid/solver/pid_solver.cpp'
MUTATIONS=[
('single keeps hysteresis',C,'return integral_separation(threshold, 0.0f).i_sep_hysteresis(false);',
 'return integral_separation(threshold, 0.0f);'),
('single keeps previous resume',C,'integral_separation(threshold, 0.0f)',
 'integral_separation(threshold, tunings_.thresh_i_resume_)'),
('single takes absolute threshold',C,'integral_separation(threshold, 0.0f)',
 'integral_separation(threshold >= 0.0f ? threshold : -threshold, 0.0f)'),
('combined ignores freeze',C,'thresh_i_sep(threshold_freeze)',
 'thresh_i_sep((static_cast<void>(threshold_freeze), tunings_.thresh_i_sep_))'),
('combined ignores resume',C,'thresh_i_resume(threshold_resume)',
 'thresh_i_resume((static_cast<void>(threshold_resume), tunings_.thresh_i_resume_))'),
('combined disables hysteresis',C,'thresh_i_resume(threshold_resume).i_sep_hysteresis(true)',
 'thresh_i_resume(threshold_resume).i_sep_hysteresis(false)'),
('combined swaps thresholds',C,'thresh_i_sep(threshold_freeze).thresh_i_resume(threshold_resume)',
 'thresh_i_sep(threshold_resume).thresh_i_resume(threshold_freeze)'),
('combined silently repairs invalid pair',C,'thresh_i_resume(threshold_resume)',
 'thresh_i_resume(threshold_resume < threshold_freeze ? threshold_resume : 0.0f)'),
('default enabled',C,'bool i_sep_hysteresis_ = false','bool i_sep_hysteresis_ = true'),
('history initially frozen',H,'bool integral_frozen_ = false','bool integral_frozen_ = true'),
('ignore history',I,'tunings.i_sep_hysteresis_ && previous.integral_frozen_', 'tunings.i_sep_hysteresis_ && (previous.integral_frozen_ && false)'),
('ignore switch',I,'tunings.i_sep_hysteresis_ && previous.integral_frozen_', 'previous.integral_frozen_'),
('exclude endpoint',I,'<= threshold','< threshold'),
('never reopen',I,'? tunings.thresh_i_resume_ : tunings.thresh_i_sep_', '? -1.0f : tunings.thresh_i_sep_'),
('missing history write',P,'output, integral.is_frozen_', 'output, false'),
('blocked means frozen',P,'output, integral.is_frozen_', 'output, integral.is_frozen_ || integral.is_blocked_'),
('equal thresholds valid',K,'tunings.thresh_i_resume_ < tunings.thresh_i_sep_', 'tunings.thresh_i_resume_ <= tunings.thresh_i_sep_'),
('negative resume valid',K,'|| tunings.thresh_i_resume_ < 0.0f', '|| false'),
('nonfinite resume valid',K,'!std::isfinite(tunings.thresh_i_resume_)', 'false'),
('initialize keeps gate',S,'initial.d_filter_output_, initial.output_, false', 'initial.d_filter_output_, initial.output_, history_.integral_frozen_'),
('premature gate commit',S,'auto candidate = Core::calc(configuration_, history_, input);',
 'history_.integral_frozen_ = (input.command_ - input.measure_) > configuration_.tunings_.thresh_i_sep_;\n    auto candidate = Core::calc(configuration_, history_, input);'),
]
if __name__=='__main__':
    verify_suite('pid_hysteresis',[C,H,I,K,P,S],
                 ['tests/pid_hysteresis_test.cpp'],[],MUTATIONS,[],
                 'ctlkit predicates require finite-value checks')
