#!/usr/bin/env python3
"""Compiled state-checkpoint defects must fail the twin-instance rollback properties.

A checkpoint must carry every field a PID call can change, and rollback must restore all of them.
"""
from check_mutation_support import verify_suite
S='pid/solver/pid_solver.cpp'; H='pid/solver/pid_solver.hpp'; T='pid/solver/contracts/checkpoint.hpp'
SAVED='{history_, state_, status_, input_fault_}'
MUTATIONS=[
('rollback omits history',H,'        history_ = checkpoint.history_;\n',''),
('rollback omits observation',H,'        state_ = checkpoint.state_;\n',''),
('rollback omits status',H,'        status_ = checkpoint.status_;\n',''),
('rollback omits fault',H,'        input_fault_ = checkpoint.input_fault_;\n',''),
('checkpoint omits history',H,SAVED,'{History{}, state_, status_, input_fault_}'),
('checkpoint omits observation',H,SAVED,'{history_, State{}, status_, input_fault_}'),
('checkpoint omits status',H,SAVED,'{history_, state_, Status{}, input_fault_}'),
('checkpoint omits fault',H,SAVED,'{history_, state_, status_, false}'),
('rollback revalidates fault',H,'        input_fault_ = checkpoint.input_fault_;\n',
 '        input_fault_ = checkpoint.input_fault_ && configuration_error_ != Error::none;\n'),
]
if __name__=='__main__':
    verify_suite('pid_checkpoint',['pid/core/pid.cpp',S,H,T],['tests/pid_checkpoint_test.cpp'],
                 [T,H],MUTATIONS,[],'')
