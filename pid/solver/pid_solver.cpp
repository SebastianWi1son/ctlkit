#include "pid/solver/pid_solver.hpp"
#include "pid/core/kernel_impl.hpp"
#include "pid/solver/check/configuration.hpp"
#include "pid/solver/check/input.hpp"
#include "pid/core/math/limits.hpp"
#include "pid/solver/check/period.hpp"
#include "pid/solver/check/snapshot.hpp"

#include <cmath>

namespace ctl::pid {

namespace {

Error check_configuration(const Config &configuration, const PeriodPolicy &period_policy) {
    const auto error = check::validate_configuration(configuration);
    if (error != Error::none) { return error; }
    return check::validate_period_policy(period_policy);
}

}

PID::PID(const Config &configuration) : PID(configuration, PeriodPolicy{}) {}

PID::PID(const Config &configuration, const PeriodPolicy &period_policy)
    : configuration_(configuration), period_policy_(period_policy),
      configuration_error_(check_configuration(configuration, period_policy)) {
    input_fault_ = configuration_error_ != Error::none;
}

Result PID::solve(float command, float measure, float dt, const Ports *ports) {
    return solve_tick(command, measure, dt, ports, nullptr);
}

Result PID::solve_with_diagnostics(float command, float measure, float dt,
                                   Diagnostics &diagnostics, const Ports *ports) {
    diagnostics = {};
    return solve_tick(command, measure, dt, ports, &diagnostics);
}

Result PID::solve_tick(float command, float measure, float dt, const Ports *ports,
                       Diagnostics *diagnostics) {
    const auto error_configuration = configuration_error();
    if (error_configuration != Error::none) { return reject_tick(error_configuration); }

    // 在读取外部端口前拒绝无效标量，保留旧调用顺序。
    if (!std::isfinite(command) || !std::isfinite(measure)) { return reject_tick(Error::invalid_input); }
    if (!std::isfinite(dt)) { return reject_tick(Error::invalid_dt); }

    auto input = check::snapshot_input(command, measure, dt, ports);
    const auto error_input = check::validate_input(input);
    if (error_input != Error::none) { return reject_tick(error_input); }

    const auto period = check::resolve_period(input.dt_, period_policy_);
    if (period.error_ != Error::none) { return reject_tick(period.error_); }
    input.dt_ = period.dt_;
    // Divisions only when dt differs from the cached one; set_gains and restore clear the cache.
    if (coefficients_.dt_ != input.dt_) {
        coefficients_ = detail::prepare<detail::FullFeatures>(configuration_, input.dt_);
    }

    // 内核只在全部检查通过后才原地写历史与观测，失败拍两者保持不变，不再经过候选副本。
    StepStatus step_status;
    const auto error_step = detail::step<detail::FullFeatures>(configuration_, coefficients_, history_, input,
                                                               history_, state_, step_status, diagnostics);
    if (error_step != CoreError::none && diagnostics != nullptr) { *diagnostics = {}; }
    if (error_step == CoreError::tracking_unreachable) { return reject_tick(Error::tracking_unreachable); }
    if (error_step != CoreError::none) { return reject_tick(Error::numerical_failure); }

    status_ = {
        step_status.out_saturated_, step_status.i_saturated_,
        step_status.i_frozen_, period.substituted_, step_status.i_blocked_, step_status.tracking_
    };

    return {state_.output_, Error::none};
}

float PID::calc(float command, float measure, float dt, const Ports *ports) {
    return solve(command, measure, dt, ports).value_;
}

Result PID::reject_tick(Error error) {
    input_fault_ = true;
    return {history_.output_previous_, error};
}

void PID::reset() {
    history_ = {};
    state_ = {};
    status_ = {};
    input_fault_ = configuration_error() != Error::none;
}

void PID::set_integral(float value) {
    if (configuration_error() != Error::none || !std::isfinite(value)) {
        input_fault_ = true;
        return;
    }

    // 保留旧语义：注入积分不改最近一拍的观测记录。
    history_.integral_ = detail::clamp_value(value, configuration_.limits_.i_range_);
}

void PID::set_gains(const Gains &gains) {
    if (!check::gains_valid(gains)) {
        input_fault_ = true;
        return;
    }

    configuration_.gains_ = gains;
    configuration_error_ = check_configuration(configuration_, period_policy_);
    coefficients_ = {};
}

bool PID::initialize(const InitialState &initial) {
    const float term_proportional = configuration_.gains_.kp_ * initial.error_prev_;
    const bool finite = std::isfinite(initial.error_prev_)
        && std::isfinite(initial.measure_prev_)
        && std::isfinite(initial.integral_)
        && std::isfinite(initial.d_filter_output_)
        && std::isfinite(initial.output_)
        && std::isfinite(term_proportional);

    if (configuration_error() != Error::none || !finite
        || detail::clamp_value(initial.integral_, configuration_.limits_.i_range_) != initial.integral_
        || detail::clamp_value(initial.output_, configuration_.limits_.out_range_) != initial.output_) {
        input_fault_ = true;
        return false;
    }

    history_ = {
        initial.integral_, initial.error_prev_, initial.measure_prev_,
        initial.d_filter_output_, initial.output_, false
    };
    state_ = {
        initial.error_prev_, term_proportional, initial.d_filter_output_,
        initial.integral_, initial.output_, 0.0f
    };
    status_ = {};

    // 成功初始化仍保留粘滞故障；reset 按配置有效性重设，restore 采用快照锁存。
    return true;
}

Snapshot PID::snapshot() const {
    return {Snapshot::version_supported, configuration_, period_policy_, history_, state_, status_, input_fault_};
}

bool PID::restore(const Snapshot &snapshot) {
    if (!check::validate_snapshot(snapshot, configuration_, period_policy_)) {
        input_fault_ = true;
        return false;
    }
    configuration_ = snapshot.configuration_;
    configuration_error_ = check_configuration(configuration_, period_policy_);
    coefficients_ = {};
    history_ = snapshot.history_;
    state_ = snapshot.state_;
    status_ = snapshot.status_;
    input_fault_ = snapshot.input_fault_;
    return true;
}

}
