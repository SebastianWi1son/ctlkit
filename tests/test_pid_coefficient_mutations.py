#!/usr/bin/env python3
"""Compiled coefficient-cache defects must fail the spec-formula and cache-free twin tests.

The cache must be refreshed when dt or the configuration changes, and every cached factor must keep
the documented operand order, so cached and fresh factors give the same bits.
"""
from check_mutation_support import verify_suite
P='pid/core/pid.cpp'; E='pid/core/kernel_impl.hpp'; S='pid/solver/pid_solver.cpp'; D='pid/core/terms/derivative.hpp'; I='pid/core/terms/integral.hpp'
MUTATIONS=[
('gain change keeps factors',S,'configuration_.gains_ = gains;\n    configuration_error_ = check_configuration(configuration_, period_policy_);\n    coefficients_ = {};',
 'configuration_.gains_ = gains;\n    configuration_error_ = check_configuration(configuration_, period_policy_);'),
('restore keeps factors',S,'configuration_ = snapshot.configuration_;\n    configuration_error_ = check_configuration(configuration_, period_policy_);\n    coefficients_ = {};',
 'configuration_ = snapshot.configuration_;\n    configuration_error_ = check_configuration(configuration_, period_policy_);'),
('cache key ignores dt',S,'if (coefficients_.dt_ != input.dt_)','if (coefficients_.dt_ == 0.0f)'),
# No reassociation of ki * dt * 0.5 is listed: every one is an equivalent mutant, because scaling by
# a power of two is exact. Its order still matters with the error sum, covered below.
('derivative factor reassociated',E,'-gains.kd_ * (1.0f / dt);','-(gains.kd_ / dt);'),
('filter factor reassociated',E,'dt / (tunings.d_filter_Tf_ + dt);','1.0f / (tunings.d_filter_Tf_ / dt + 1.0f);'),
('filter complement recomputed',E,'coefficients.filter_keep_ = 1.0f - coefficients.filter_alpha_;',
 'coefficients.filter_keep_ = tunings.d_filter_Tf_ / (tunings.d_filter_Tf_ + dt);'),
('filter update reassociated',D,'coefficients.filter_alpha_ * raw_derivative + coefficients.filter_keep_ * previous.output_derivative_',
 'previous.output_derivative_ + coefficients.filter_alpha_ * (raw_derivative - previous.output_derivative_)'),
('integral increment reassociated',I,'coefficients.integral_ * error_sum','(static_cast<void>(error_sum), coefficients.integral_ * error + coefficients.integral_ * previous.error_previous_)'),
('feedback factor reassociated',E,'? dt / (tunings.back_calculation_Tt_ + dt) : 0.0f;','? 1.0f / (tunings.back_calculation_Tt_ / dt + 1.0f) : 0.0f;'),
('feedback factor missing',E,'? dt / (tunings.back_calculation_Tt_ + dt) : 0.0f;','? 0.0f : 0.0f;'),
]
if __name__=='__main__':
    verify_suite('pid_coefficient',[P,E,S,D,I,'pid/solver/pid_solver.hpp','pid/core/kernel.hpp'],
                 ['tests/pid_coefficient_test.cpp'],['pid/core/kernel.hpp'],MUTATIONS,[],'')
