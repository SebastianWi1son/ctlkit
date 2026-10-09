#!/usr/bin/env python3
"""Compiled checkpoint defects must fail independent snapshot-pair replay."""
from check_mutation_support import ROOT, verify_suite
S='pid/solver/pid_solver.cpp'; K='pid/solver/check/snapshot.hpp'; T='pid/solver/contracts/snapshot.hpp'
MUTATIONS=[
('unsupported version accepted',K,'snapshot.version_ != Snapshot::version_supported','false'),
('invalid config accepted',K,'validate_configuration(snapshot.configuration_) != Error::none','false'),
('invalid period accepted',K,'validate_period_policy(snapshot.period_policy_) != Error::none','false'),
('numeric snapshot unchecked',K,'!std::isfinite(value)','(static_cast<void>(value), false)'),
('output cache link ignored',K,'!same_float(history.output_previous_, state.output_)','false'),
('derivative cache link ignored',K,'!same_float(history.output_derivative_, state.d_term_)','false'),
('error cache link ignored',K,'!same_float(history.error_previous_, state.error_)','false'),
('stored integral range ignored',K,'detail::clamp_value(history.integral_, saved.limits_.i_range_) != history.integral_','false'),
('displayed integral range ignored',K,'detail::clamp_value(state.integral_, saved.limits_.i_range_) != state.integral_','false'),
('output range ignored',K,'detail::clamp_value(state.output_, saved.limits_.out_range_) != state.output_','false'),
('immutable tuning changed',K,'!same_tunings(saved.tunings_, configuration.tunings_)','false'),
('period binding ignored',K,'!same_period_policy(snapshot.period_policy_, period_policy)','(static_cast<void>(period_policy), false)'),
('signed zero ignored',K,'first == second && (first != 0.0f || std::signbit(first) == std::signbit(second))','first == second'),
('separation memory mismatch allowed',K,'history.integral_frozen_ != status.i_frozen_','false'),
('tracking contradiction allowed',K,'if (status.i_frozen_ || status.i_blocked_ || status.i_saturated_ || status.out_saturated_)','if (false)'),
('contradictory integral flags allowed',K,'(status.i_frozen_ && (status.i_blocked_ || status.i_saturated_))','false'),
('history not restored',S,'history_ = snapshot.history_;',''),
('observations not restored',S,'state_ = snapshot.state_;',''),
('status not restored',S,'status_ = snapshot.status_;',''),
('gains not restored',S,'configuration_ = snapshot.configuration_;',''),
('fault not restored',S,'input_fault_ = snapshot.input_fault_;',''),
('failed restoration not latched',S,'if (!check::validate_snapshot(snapshot, configuration_, period_policy_)) {\n        input_fault_ = true;',
 'if (!check::validate_snapshot(snapshot, configuration_, period_policy_)) {\n        input_fault_ = false;'),
('invalid restoration partially writes history',S,'if (!check::validate_snapshot(snapshot, configuration_, period_policy_)) {',
 'history_ = snapshot.history_;\n    if (!check::validate_snapshot(snapshot, configuration_, period_policy_)) {'),
('snapshot history omitted',S,'configuration_, period_policy_, history_, state_, status_, input_fault_',
 'configuration_, period_policy_, History{}, state_, status_, input_fault_'),
('snapshot observation omitted',S,'configuration_, period_policy_, history_, state_, status_, input_fault_',
 'configuration_, period_policy_, history_, State{}, status_, input_fault_'),
('snapshot status omitted',S,'configuration_, period_policy_, history_, state_, status_, input_fault_',
 'configuration_, period_policy_, history_, state_, Status{}, input_fault_'),
('snapshot fault omitted',S,'configuration_, period_policy_, history_, state_, status_, input_fault_',
 'configuration_, period_policy_, history_, state_, status_, false'),
('snapshot policy omitted',S,'configuration_, period_policy_, history_, state_, status_, input_fault_',
 'configuration_, PeriodPolicy{}, history_, state_, status_, input_fault_'),
]
if __name__=='__main__':
    vectors=sorted(str(p) for p in (ROOT/'tests/golden/pid_snapshot').glob('*.csv'))
    if not vectors: raise RuntimeError('missing independent checkpoint fixtures')
    verify_suite('pid_snapshot',['pid/core/pid.cpp',S,K,T],['tests/pid_snapshot_test.cpp'],
                 [K,T,'pid/solver/pid_solver.hpp'],MUTATIONS,[K],
                 'ctlkit predicates require finite-value checks',vectors)
