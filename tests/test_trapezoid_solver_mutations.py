"""Independent golden replay, online lifecycle defects and prescribed core faults."""
import argparse
import re
from pathlib import Path
import subprocess
import tempfile
from check_mutation_support import ROOT, verify_suite

SOLVER = 'planning/trapezoid/solver/trapezoid_solver.cpp'
PLAN = 'planning/trapezoid/solver/solve/plan.cpp'
TIME = 'planning/trapezoid/solver/solve/time.hpp'
CONFIG = 'planning/trapezoid/solver/check/configuration.hpp'
EVALUATE = 'planning/trapezoid/solver/check/evaluate.hpp'
RESULT = 'planning/trapezoid/solver/contracts/result.hpp'
CORE = 'planning/trapezoid/core/trapezoid.cpp'
UNITS = [CORE, 'planning/trapezoid/core/plan/profile_construction.cpp',
         'planning/trapezoid/core/evaluate/phase_reference.cpp', SOLVER, PLAN]
HEADERS = ['planning/trapezoid/solver/trapezoid_solver.hpp',
           'planning/trapezoid/solver/solve/plan.hpp', TIME, CONFIG, EVALUATE, RESULT,
           'planning/trapezoid/solver/contracts/error.hpp']
MUTATIONS = [
    ('same-goal replanning', SOLVER, 'const bool target_changed = !runtime_.has_target_ || target != runtime_.target_;', 'const bool target_changed = true;'),
    ('clock commit omitted', SOLVER, 'candidate.elapsed_ = elapsed;', 'candidate.elapsed_ = 0.0f;'),
    ('new target clock retained', SOLVER, 'candidate.elapsed_ = 0.0f;', '(void)candidate.elapsed_;'),
    ('rejected goal clears clock', SOLVER, 'if (error_target != SolverError::none) { return reject_tick(error_target); }', 'if (error_target != SolverError::none) { runtime_.elapsed_ = 0.0f; return reject_tick(error_target); }'),
    ('invalid target category', SOLVER, 'if (error_target != SolverError::none) { return reject_tick(error_target); }', 'if (false) { return reject_tick(error_target); }'),
    ('invalid dt accepted in bypass', SOLVER, 'if (error_dt != SolverError::none) { return reject_tick(error_dt); }', 'if (false) { return reject_tick(error_dt); }'),
    ('failed plan accepted', SOLVER, 'if (plan.error_ != SolverError::none) { return reject_tick(plan.error_); }', 'if (false) { return reject_tick(plan.error_); }'),
    ('initial validation omitted', SOLVER, 'if (error_initial != SolverError::none) { return error_initial; }', 'if (false) { return error_initial; }'),
    ('configuration validation omitted', SOLVER, 'if (error != SolverError::none) { return error; }', 'if (false) { return error; }'),
    ('reset omitted', SOLVER, '    runtime_ = {};', '    (void)runtime_;'),
    ('initialization flag omitted', SOLVER, 'candidate.initialized_ = true;', 'candidate.initialized_ = false;'),
    ('finished premature', SOLVER, 'candidate.finished_ = elapsed >= candidate.profile_.duration_;', 'candidate.finished_ = true;'),
    ('last accepted reference lost', SOLVER, 'return {runtime_.reference_, error, runtime_.finished_, runtime_.mode_, runtime_.issue_};', 'return {{}, error, runtime_.finished_, runtime_.mode_, runtime_.issue_};'),
    ('bypass reason omitted', PLAN, 'candidate.issue_ = TargetIssue::insufficient_braking_span;', 'candidate.issue_ = TargetIssue::none;'),
    ('bypass equality rejected', PLAN, 'direction * residual < 0.0f', 'direction * residual <= 0.0f'),
    ('bypass behind accepted', PLAN, 'direction * span_target >= 0.0f', '(static_cast<void>(span_target), true)'),
    ('bypass mode lost', PLAN, 'candidate.mode_ = TargetMode::bypassed;', 'candidate.mode_ = TargetMode::planned;'),
    ('clock cap omitted', TIME, 'if (dt >= remaining)', 'if (false && dt >= remaining)'),
    ('clock stagnation accepted', TIME, 'candidate <= elapsed', 'false'),
    ('elapsed range omitted', TIME, 'elapsed > duration', 'false'),
    ('clock dt guard omitted', TIME, 'dt <= 0.0f', 'false'),
    ('invalid policy accepted', CONFIG, 'return SolverError::invalid_policy;', 'return SolverError::none;'),
    ('rate limit omitted', EVALUATE, 'std::fabs(reference.rate_) > constraints.max_rate_', 'false'),
    ('accel limit omitted', EVALUATE, 'std::fabs(reference.accel_) > constraints.max_accel_', 'false'),
    ('unavailable result accepted', RESULT, 'SolverError error_ = SolverError::not_initialized;', 'SolverError error_ = SolverError::none;'),
]
FIXTURES = [ROOT / 'tests/golden' / f'trapezoid_{name}.csv' for name in
            ('cruise', 'cruise_negative', 'triangle', 'initial_rate', 'crossing',
             'crossing_negative', 'crossing_shifted', 'braking_boundary', 'initial_away', 'stationary')]


def verify_faults(cxx):
    faults = [
        ('nonfinite value', 0, SOLVER, 'check::validate_reference_limits(reference, constraints_)'),
        ('rate above limit', 1, SOLVER, 'check::validate_reference_limits(reference, constraints_)'),
        ('accel above limit', 2, SOLVER, 'check::validate_reference_limits(reference, constraints_)'),
        ('invalid profile structure', 3, PLAN, 'check::validate_profile_structure(candidate.profile_)'),
        ('construction overflow', 4, PLAN, 'check::validate_phase_evaluation_numerics(phase, phase.duration_)'),
        ('query overflow', 5, SOLVER, 'check::validate_profile_evaluation_numerics(candidate.profile_, elapsed, &reference)'),
        ('nonfinite rate', 6, SOLVER, 'check::validate_reference_limits(reference, constraints_)'),
        ('nonfinite accel', 7, SOLVER, 'check::validate_reference_limits(reference, constraints_)'),
        ('invalid reused solution', 8, PLAN, '!solution.numerics_valid_'),
        ('same-goal arithmetic failure', 9, SOLVER, 'check::validate_profile_evaluation_numerics(candidate.profile_, elapsed, &reference)'),
        ('same-goal output corruption', 10, SOLVER, 'check::validate_reference_limits(reference, constraints_)'),
    ]
    with tempfile.TemporaryDirectory(prefix='ctlkit_trapezoid_solver_faults_') as temporary:
        directory = Path(temporary)
        # Shadow the real inline definition in every translation unit. Keep its
        # arithmetic under a reference name, then inject only prescribed output.
        evaluation = 'planning/trapezoid/solver/check/evaluate_numerics.hpp'
        shadow = directory / evaluation
        shadow.parent.mkdir(parents=True)
        original_evaluation = (ROOT / evaluation).read_text()
        shadow.write_text(original_evaluation.replace(
            'validate_profile_evaluation_numerics(',
            'validate_profile_evaluation_numerics_reference(')
            + '\n#include "tests/trapezoid_solver_evaluation_fault.hpp"\n')
        for label, kind, source, guard in faults:
            original = (ROOT / source).read_text()
            if original.count(guard) != 1:
                raise RuntimeError(f'{label}: stale or ambiguous guard anchor')
            for broken in (False, True):
                changed = directory / Path(source).name
                condition = re.escape(guard) if kind == 8 else re.escape(guard) + r'\s*!= SolverError::none'
                if len(re.findall(condition, original)) != 1:
                    raise RuntimeError(f'{label}: stale guard condition')
                # Keep the call for warning-clean compilation, discard its result.
                ineffective = re.sub(condition, f'(static_cast<void>({guard}), false)', original)
                changed.write_text(ineffective if broken else original)
                executable = directory / 'probe'
                units = [changed if unit == source else ROOT / unit for unit in UNITS if unit not in (CORE, 'planning/trapezoid/core/plan/profile_construction.cpp')]
                flags = [cxx, '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                         f'-DFAULT_KIND={kind}', '-I', str(directory), '-I', str(ROOT)]
                result = subprocess.run(flags + list(map(str, units))
                    + [str(ROOT / 'tests/trapezoid_solver_fault_test.cpp'), '-o', str(executable)],
                    capture_output=True, text=True)
                if result.returncode:
                    raise RuntimeError(f'{label}: compile failure is not detection\n{result.stderr}')
                result = subprocess.run([str(executable)], capture_output=True, text=True)
                if result.returncode != (1 if broken else 0):
                    raise RuntimeError(f'{label}: unexpected exit {result.returncode}\n{result.stdout}{result.stderr}')
            if kind in (9, 10):
                # A normal tick uses live runtime: detect a write before checks.
                early = original.replace('        ReferenceState reference;',
                    '        candidate.elapsed_ = elapsed;\n        ReferenceState reference;', 1)
                changed.write_text(early)
                result = subprocess.run(flags + list(map(str, units))
                    + [str(ROOT / 'tests/trapezoid_solver_fault_test.cpp'), '-o', str(executable)],
                    capture_output=True, text=True)
                if result.returncode:
                    raise RuntimeError(f'{label}: early-write defect must compile\n{result.stderr}')
                result = subprocess.run([str(executable)], capture_output=True, text=True)
                if result.returncode != 1:
                    raise RuntimeError(f'{label}: premature live-clock write was not detected')
            print(f'{label}: prescribed fault rejected; guard defect detected', flush=True)


if __name__ == '__main__':
    verify_suite('trapezoid_solver', UNITS + [TIME, CONFIG, EVALUATE, RESULT],
                 ['tests/trapezoid_solver_test.cpp'], HEADERS, MUTATIONS, [SOLVER, PLAN, TIME],
                 'ctlkit predicates require finite-value checks', FIXTURES)
    parser = argparse.ArgumentParser()
    parser.add_argument('--cxx', default='g++')
    verify_faults(parser.parse_args().cxx)
