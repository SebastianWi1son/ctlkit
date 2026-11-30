#!/usr/bin/env python3
"""Mutate actual PID units/headers; compilation failure is never detection."""
import argparse
import json
from pathlib import Path
import shlex
import subprocess
import tempfile

from check_mutation_support import ROOT, verify_suite

CORE = 'pid/core/pid.cpp'
KERNEL = 'pid/core/kernel_impl.hpp'
DERIVATIVE = 'pid/core/terms/derivative.hpp'
INTEGRAL = 'pid/core/terms/integral.hpp'
SOLVER = 'pid/solver/pid_solver.cpp'
CONFIGURATION = 'pid/solver/check/configuration.hpp'
INPUT = 'pid/solver/check/input.hpp'
MATH = 'pid/core/math/limits.hpp'
TYPES = 'pid/core/contracts/configuration.hpp'
PERIOD = 'pid/solver/check/period.hpp'
PERIOD_TYPES = 'pid/solver/contracts/period.hpp'
HEADERS = [
    TYPES, 'pid/core/pid.hpp', 'pid/solver/pid_solver.hpp',
    'pid/solver/contracts/error.hpp', 'pid/core/contracts/history.hpp',
    'pid/core/contracts/step.hpp', 'pid/solver/contracts/result.hpp',
    'pid/solver/contracts/input.hpp', 'pid/core/kernel.hpp', KERNEL,
    CONFIGURATION, INPUT, MATH, DERIVATIVE, INTEGRAL, PERIOD, PERIOD_TYPES,
]
SOURCES = [CORE, KERNEL, SOLVER, CONFIGURATION, INPUT, MATH, TYPES, DERIVATIVE, INTEGRAL]
DIAGNOSTIC = 'ctlkit predicates require finite-value checks'
REJECT = 'Result PID::reject_tick(Error error) {\n    input_fault_ = true;'
CANDIDATE_REJECTION = 'if (error_step != CoreError::none) { return reject_tick(Error::numerical_failure); }'
# The kernel writes history and observation in place; a write on the integral failure branch is a partial commit.
KERNEL_REJECTION = 'integral)) {\n                return CoreError::numerical_failure;'

MUTATIONS = [
    ('constructor fault', SOLVER,
     'configuration_error_(check_configuration(configuration, period_policy)) {\n    input_fault_ = configuration_error_ != Error::none;',
     'configuration_error_(check_configuration(configuration, period_policy)) {\n    input_fault_ = false;'),
    ('solve configuration', SOLVER,
     'if (error_configuration != Error::none)', 'if (error_configuration != Error::none && false)'),
    ('reset configuration fault', SOLVER,
     'status_ = {};\n    input_fault_ = configuration_error() != Error::none;',
     'status_ = {};\n    input_fault_ = false;'),
    ('negative Tf', CONFIGURATION, '&& tunings.d_filter_Tf_ >= 0.0f', ''),
    ('integral injection', SOLVER,
     'configuration_error() != Error::none || !std::isfinite(value)', 'false'),
    ('gain group injection', SOLVER, 'if (!check::gains_valid(gains))', 'if (false)'),
    ('initialization configuration', SOLVER,
     'configuration_error() != Error::none || !finite', '!finite'),
    ('P clamp masks overflow', KERNEL, 'gains.kp_ * error;',
     'detail::clamp_value(gains.kp_ * error, configuration.limits_.out_range_);'),
    ('D difference clamp', DERIVATIVE, '(input.measure_ - previous.measure_previous_)',
     '(input.measure_ - previous.measure_previous_ > 3.402823466e+38f ? 3.402823466e+38f'
     ' : input.measure_ - previous.measure_previous_ < -3.402823466e+38f ? -3.402823466e+38f'
     ' : input.measure_ - previous.measure_previous_)'),
    ('D factor clamp', KERNEL, 'coefficients.derivative_ = -gains.kd_ * (1.0f / dt);',
     'coefficients.derivative_ = detail::clamp_value(-gains.kd_ * (1.0f / dt), LimitRange{true, -3.402823466e+38f, 3.402823466e+38f});'),
    ('D raw clamp', DERIVATIVE, 'coefficients.filter_alpha_ * raw_derivative',
     'coefficients.filter_alpha_ * (raw_derivative > 1.0f ? 1.0f : raw_derivative < -1.0f ? -1.0f : raw_derivative)'),
    ('integral candidates', INTEGRAL,
     'if (!std::isfinite(integral_requested)) { return false; }', 'if (false) { return false; }'),
    ('conditional baseline', INTEGRAL, 'if (!std::isfinite(base_output))', 'if (false)'),
    ('P/D clamp masks overflow', KERNEL, 'term_proportional + term_derivative;',
     'detail::clamp_value(term_proportional + term_derivative, configuration.limits_.out_range_);'),
    ('output request before clamp', KERNEL, 'if (!std::isfinite(output_requested))', 'if (false)'),
    ('filter history partial write', KERNEL, KERNEL_REJECTION,
     KERNEL_REJECTION.replace('{\n', '{\n            history_next.output_derivative_ = term_derivative;\n')),
    ('observation partial write', KERNEL, KERNEL_REJECTION,
     KERNEL_REJECTION.replace('{\n', '{\n            observation.p_term_ = term_proportional;\n')),
    ('history committed before checks', KERNEL,
     '    float non_integral = term_proportional + term_derivative;',
     '    history_next.output_derivative_ = term_derivative;\n    float non_integral = term_proportional + term_derivative;'),
    ('integral fault accepted', INTEGRAL,
     'if (!std::isfinite(integral_requested)) { return false; }', 'if (!std::isfinite(integral_requested)) { return true; }'),
    ('reject error history reset', SOLVER, REJECT, REJECT + ' history_.error_previous_ = 0.0f;'),
    ('reject measurement history reset', SOLVER, REJECT, REJECT + ' history_.measure_previous_ = 0.0f;'),
    ('reject status reset', SOLVER, REJECT, REJECT + ' status_ = {};'),
    ('reject fault omitted', SOLVER, REJECT, REJECT.replace('true', 'false')),
    ('reject output changed', SOLVER,
     'return {history_.output_previous_, error};', 'return {0.0f, error};'),
    ('early dt status write', SOLVER,
     'input.dt_ = period.dt_;',
     'input.dt_ = period.dt_; status_.dt_rejected_ = period.substituted_;'),
    ('disabled range clamps', MATH, 'if (!range.enabled_) { return value; }', ''),
    ('output interval validation', CONFIGURATION, 'range_valid(limits.out_range_)', 'true'),
    ('integral interval validation', CONFIGURATION, 'range_valid(limits.i_range_)', 'true'),
    ('lower endpoint finite', CONFIGURATION, '!std::isfinite(range.lower_)', 'false'),
    ('upper endpoint finite', CONFIGURATION, '!std::isfinite(range.upper_)', 'false'),
    ('zero below range', CONFIGURATION, 'range.lower_ <= 0.0f', 'true'),
    ('zero above range', CONFIGURATION, 'range.upper_ >= 0.0f', 'true'),
    ('integral injection interval', SOLVER,
     'history_.integral_ = detail::clamp_value(value, configuration_.limits_.i_range_);',
     'history_.integral_ = value;'),
    ('initialize integral interval', SOLVER,
     'detail::clamp_value(initial.integral_, configuration_.limits_.i_range_)', 'initial.integral_'),
    ('initialize output interval', SOLVER,
     'detail::clamp_value(initial.output_, configuration_.limits_.out_range_)', 'initial.output_'),
    ('FF silently sanitized', INPUT, 'ports->limit_neg_, ports->feedforward_, ports->tracking_,',
     'ports->limit_neg_, std::isfinite(ports->feedforward_) ? ports->feedforward_ : 0.0f, ports->tracking_,'),
    ('FF sum overflow hidden', KERNEL, 'non_integral += input.feedforward_;',
     'non_integral = detail::clamp_value(non_integral + input.feedforward_, configuration.limits_.out_range_);'),
    ('FF cache committed early', SOLVER,
     'if (error_input != Error::none)', 'state_.ff_term_ = input.feedforward_; if (error_input != Error::none)'),
    ('FF observation omitted', KERNEL,
     'error, term_proportional, term_derivative, integral.value_, output, input.feedforward_',
     'error, term_proportional, term_derivative, integral.value_, output, 0.0f'),
    ('FF initialize cache omitted', SOLVER,
     'initial.integral_, initial.output_, 0.0f', 'initial.integral_, initial.output_, state_.ff_term_'),
]
for term in ('gains.kp_', 'gains.ki_', 'gains.kd_',
             'tunings.thresh_i_sep_', 'tunings.d_filter_Tf_'):
    MUTATIONS.append(('configuration ' + term, CONFIGURATION, f'std::isfinite({term})', 'true'))
for name, write in (
    ('error history', 'history_next.error_previous_ = error;'),
    ('measurement history', 'history_next.measure_previous_ = input.measure_;'),
):
    MUTATIONS.append(('late ' + name + ' write', KERNEL, KERNEL_REJECTION,
        KERNEL_REJECTION.replace('{\n', '{\n            ' + write + '\n')))
MUTATIONS.append(('late status write', SOLVER, CANDIDATE_REJECTION,
    'if (error_step != CoreError::none) { status_ = {}; return reject_tick(Error::numerical_failure); }'))

# The builder properties are literal identities of prescribed configuration.
for name, before, after in (
    ('output symmetric argument', 'return out_range(-magnitude, magnitude);', 'return out_range(-magnitude, 2 * magnitude);'),
    ('integral symmetric argument', 'return i_range(-magnitude, magnitude);', 'return i_range(-magnitude, 2 * magnitude);'),
    ('output range disabled', 'limits_.out_range_ = {true, lower, upper};', 'limits_.out_range_ = {false, lower, upper};'),
    ('integral range disabled', 'limits_.i_range_ = {true, lower, upper};', 'limits_.i_range_ = {false, lower, upper};'),
    ('output unlimited leaves endpoints', 'limits_.out_range_ = {};', 'limits_.out_range_.enabled_ = false;'),
    ('integral unlimited leaves endpoints', 'limits_.i_range_ = {};', 'limits_.i_range_.enabled_ = false;'),
    ('output unlimited is zero', 'limits_.out_range_ = {};', 'limits_.out_range_ = {true, 0, 0};'),
    ('integral unlimited is zero', 'limits_.i_range_ = {};', 'limits_.i_range_ = {true, 0, 0};'),
    ('output zero is unlimited', 'return out_range(0.0f, 0.0f);', 'return out_range(LimitMode::unlimited);'),
    ('integral zero is unlimited', 'return i_range(0.0f, 0.0f);', 'return i_range(LimitMode::unlimited);'),
    ('output invalid mode sanitized', 'return out_range(1.0f, -1.0f);', 'return out_range(LimitMode::unlimited);'),
    ('integral invalid mode sanitized', 'return i_range(1.0f, -1.0f);', 'return i_range(LimitMode::unlimited);'),
):
    MUTATIONS.append((name, TYPES, before, after))

GOLDEN_MUTATIONS = [
    # pid_cache_retune retunes at an unchanged dt, so only an explicit cache reset keeps it correct.
    ('retune keeps cached factors', SOLVER,
     'configuration_.gains_ = gains;\n    configuration_error_ = check_configuration(configuration_, period_policy_);\n    coefficients_ = {};',
     'configuration_.gains_ = gains;\n    configuration_error_ = check_configuration(configuration_, period_policy_);'),
    ('FF sum omitted', KERNEL, 'non_integral += input.feedforward_;', 'non_integral += 0.0f;'),
    ('FF sign reversed', KERNEL, 'non_integral += input.feedforward_;', 'non_integral -= input.feedforward_;'),
    ('FF missing from conditional baseline', KERNEL,
     'previous, input, error, non_integral,\n',
     'previous, input, error, term_proportional + term_derivative,\n'),
    ('FF missing from total output', KERNEL,
     'const float output_requested = non_integral + integral.value_;',
     'const float output_requested = (term_proportional + term_derivative) + integral.value_;'),
    ('feedback clamped before FF', KERNEL, 'float non_integral = term_proportional + term_derivative;',
     'float non_integral = detail::clamp_value(term_proportional + term_derivative, configuration.limits_.out_range_);'),
    ('lower clamp omitted', MATH, 'if (value < range.lower_) { return range.lower_; }', ''),
    ('upper clamp omitted', MATH, 'if (value > range.upper_) { return range.upper_; }', ''),
    ('wrong integral interval', INTEGRAL,
     'clamp_if<Features::integral_limit>(integral_requested, limits.i_range_)',
     'clamp_if<Features::integral_limit>(integral_requested, limits.out_range_)'),
    ('wrong output interval', KERNEL,
     'clamp_if<Features::output_limit>(output_requested, configuration.limits_.out_range_)',
     'clamp_if<Features::output_limit>(output_requested, configuration.limits_.i_range_)'),
    ('positive CI boundary strict', INTEGRAL, 'base_output >= limits.out_range_.upper_', 'base_output > limits.out_range_.upper_'),
    ('negative CI boundary strict', INTEGRAL, 'base_output <= limits.out_range_.lower_', 'base_output < limits.out_range_.lower_'),
    ('negative CI assumes symmetry', INTEGRAL, 'base_output <= limits.out_range_.lower_', 'base_output <= -limits.out_range_.upper_'),
    ('positive CI assumes symmetry', INTEGRAL, 'base_output >= limits.out_range_.upper_', 'base_output >= -limits.out_range_.lower_'),
]

PERIOD_MUTATIONS = [
    ('minimum foundation omitted', PERIOD, 'policy.dt_min_ >= PeriodPolicy::dt_min_supported', 'true'),
    ('maximum foundation omitted', PERIOD, 'policy.dt_max_ <= PeriodPolicy::dt_max_supported', 'true'),
    ('fallback lower omitted', PERIOD, 'policy.dt_fallback_ >= policy.dt_min_', 'true'),
    ('fallback upper omitted', PERIOD, 'policy.dt_fallback_ <= policy.dt_max_', 'true'),
    ('invalid action accepted', PERIOD, 'range_valid && fallback_valid && action_valid', 'range_valid && fallback_valid && (static_cast<void>(action_valid), true)'),
    ('minimum excluded', PERIOD, 'dt >= policy.dt_min_', 'dt > policy.dt_min_'),
    ('maximum excluded', PERIOD, 'dt <= policy.dt_max_', 'dt < policy.dt_max_'),
    ('reject mode ignored', PERIOD, 'policy.action_ == PeriodAction::substitute) { return', 'true) { return'),
    ('fallback fixed again', PERIOD, 'return {policy.dt_fallback_, Error::none, true};', 'return {0.001f, Error::none, true};'),
    ('substitution flag omitted', PERIOD, 'return {policy.dt_fallback_, Error::none, true};', 'return {policy.dt_fallback_, Error::none, false};'),
    ('policy validation ignored', SOLVER, 'return check::validate_period_policy(period_policy);',
     'static_cast<void>(period_policy);\n    return Error::none;'),
    ('period error ignored', SOLVER, 'period.error_ != Error::none) { return', 'false) { return'),
    ('effective dt not applied', SOLVER, 'input.dt_ = period.dt_;', '(void)period.dt_;'),
    ('substitution not reported', SOLVER, 'period.substituted_, step_status.i_blocked_', 'false, step_status.i_blocked_'),
]

SIGNED_ZEROS = 'ctlkit PID kernel requires signed zeros'


def compiler_reports_no_signed_zeros(cxx):
    """Whether the compiler exposes -fno-signed-zeros to the preprocessor (GCC does, Clang does not)."""
    result = subprocess.run([cxx, '-x', 'c++', '-std=c++17', '-fno-signed-zeros', '-dM', '-E', '-'],
                            input='', capture_output=True, text=True, check=True)
    return '__NO_SIGNED_ZEROS__' in result.stdout


def last_signed_zero_flag(arguments):
    flags = [a for a in arguments if a in ('-fsigned-zeros', '-fno-signed-zeros')]
    return flags[-1] if flags else None


def verify_cmake_restores_signed_zeros(cxx):
    """A consumer building with -fno-signed-zeros still gets signed zeros in the PID units: the
    target's private -fsigned-zeros must come after the consumer's flags. This is the only guard
    Clang has, because the source cannot see that mode there."""
    with tempfile.TemporaryDirectory(prefix='ctlkit_signed_zeros_') as temporary:
        consumer = Path(temporary) / 'consumer'
        consumer.mkdir()
        (consumer / 'CMakeLists.txt').write_text(
            'cmake_minimum_required(VERSION 3.16)\nproject(consumer LANGUAGES CXX)\n'
            f'add_subdirectory("{ROOT / "pid"}" "ctlkit_pid")\n')
        build = Path(temporary) / 'build'
        subprocess.run(['cmake', '-S', str(consumer), '-B', str(build), '-DCMAKE_CXX_COMPILER=' + cxx,
                        '-DCMAKE_EXPORT_COMPILE_COMMANDS=ON', '-DCMAKE_CXX_FLAGS=-fno-signed-zeros'],
                       capture_output=True, text=True, check=True)
        commands = {Path(e['file']).resolve().relative_to(ROOT).as_posix(): e
                    for e in json.loads((build / 'compile_commands.json').read_text())
                    if Path(e['file']).resolve().is_relative_to(ROOT / 'pid')}
        for unit in (CORE, SOLVER):
            entry = commands.get(unit)
            if entry is None:
                raise RuntimeError(f'{unit}: no compile command from the PID target')
            arguments = entry.get('arguments') or shlex.split(entry['command'])
            if last_signed_zero_flag(arguments) != '-fsigned-zeros':
                raise RuntimeError(f'{unit}: consumer -fno-signed-zeros is not overridden by the PID target')


def verify_signed_zero_guard():
    """A disabled feature's term is added as +0.0f; -fno-signed-zeros would fold that away, so the kernel refuses it."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--cxx', default='g++')
    cxx = parser.parse_known_args()[0].cxx
    if compiler_reports_no_signed_zeros(cxx):
        for unit in (CORE, SOLVER):
            result = subprocess.run([cxx, '-std=c++17', '-fno-signed-zeros', '-fsyntax-only', '-I', str(ROOT),
                                     str(ROOT / unit)], capture_output=True, text=True)
            if result.returncode == 0 or SIGNED_ZEROS not in result.stderr:
                raise RuntimeError(f'{unit}: -fno-signed-zeros not explicitly rejected\n{result.stderr}')
        source_guard = 'source guard rejects -fno-signed-zeros'
    else:
        source_guard = 'compiler hides -fno-signed-zeros from the source, CMake guard only'
    verify_cmake_restores_signed_zeros(cxx)
    print(f'kernel signed-zero guard passed ({source_guard}; CMake restores signed zeros)', flush=True)


if __name__ == '__main__':
    # Validate every anchor before beginning the expensive compilation work.
    for name, path, before, _ in [*MUTATIONS, *GOLDEN_MUTATIONS, *PERIOD_MUTATIONS]:
        if (ROOT / path).read_text().count(before) != 1:
            raise RuntimeError('stale or ambiguous mutation anchor: ' + name)
    verify_signed_zero_guard()
    verify_suite('pid_numeric', SOURCES, ['tests/pid_numeric_test.cpp'], HEADERS,
                 MUTATIONS, [CORE, KERNEL, SOLVER, CONFIGURATION, INPUT, DERIVATIVE, INTEGRAL], DIAGNOSTIC)
    verify_suite('pid_solver', SOURCES, ['tests/pid_solver_test.cpp'], [], [
        ('held output error lost', SOLVER, 'return {history_.output_previous_, error};',
         'return {history_.output_previous_, error == Error::none ? error : Error::none};'),
        ('successful solve error', SOLVER, 'return {state_.output_, Error::none};',
         'return {state_.output_, Error::numerical_failure};'),
        ('invalid dt misclassified', SOLVER, 'return reject_tick(Error::invalid_dt);',
         'return reject_tick(Error::invalid_input);'),
        ('candidate fault misclassified', SOLVER, CANDIDATE_REJECTION,
         'if (error_step != CoreError::none) { return reject_tick(Error::invalid_input); }'),
    ], [], DIAGNOSTIC)
    vectors = sorted(str(path) for path in (ROOT / 'tests/golden').glob('pid_*.csv'))
    if not vectors:
        raise RuntimeError('missing PID golden vectors')
    verify_suite('pid_golden', SOURCES + [
        'planning/trapezoid/core/trapezoid.cpp',
        'planning/trapezoid/core/plan/profile_construction.cpp',
        'planning/trapezoid/core/evaluate/phase_reference.cpp',
    ], ['tests/golden_test.cpp'], [], GOLDEN_MUTATIONS, [], DIAGNOSTIC, vectors)

    verify_suite('pid_period', [CORE, SOLVER, PERIOD, PERIOD_TYPES],
                 ['tests/pid_period_test.cpp'], [PERIOD, PERIOD_TYPES],
                 PERIOD_MUTATIONS, [PERIOD, SOLVER], DIAGNOSTIC)
