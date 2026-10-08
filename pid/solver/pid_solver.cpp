#include "pid/solver/pid_solver.hpp"
#include "pid/core/pid.hpp"
#include "pid/solver/check/configuration.hpp"
#include "pid/solver/check/input.hpp"
#include "pid/core/math/limits.hpp"

#include <cmath>

namespace ctl::pid {

PID::PID(const Config &configuration) : configuration_(configuration) {
    input_fault_ = configuration_error() != Error::none;
}

Error PID::configuration_error() const {
    return check::validate_configuration(configuration_);
}

Result PID::solve(float command, float measure, float dt, const Ports *ports) {
    const auto error_configuration = configuration_error();
    if (error_configuration != Error::none) { return reject_tick(error_configuration); }

    // 在读取外部端口前拒绝无效标量，保留旧调用顺序。
    if (!std::isfinite(command) || !std::isfinite(measure)) { return reject_tick(Error::invalid_input); }
    if (!std::isfinite(dt)) { return reject_tick(Error::invalid_dt); }

    auto input = check::snapshot_input(command, measure, dt, ports);
    const auto error_input = check::validate_input(input);
    if (error_input != Error::none) { return reject_tick(error_input); }

    // 保留旧 PID 的周期替换策略。
    const bool dt_rejected = dt < 1e-9f || dt > 0.5f;
    if (dt_rejected) { input.dt_ = 0.001f; }

    auto candidate = Core::calc(configuration_, history_, input);
    if (candidate.error_ != CoreError::none) { return reject_tick(Error::numerical_failure); }

    // 完整候选成功后，一起更新历史与观测。
    history_ = candidate.history_;
    state_ = candidate.observation_;
    status_ = {
        candidate.status_.out_saturated_, candidate.status_.i_saturated_,
        candidate.status_.i_frozen_, dt_rejected, candidate.status_.i_blocked_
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
        initial.d_filter_output_, initial.output_
    };
    state_ = {
        initial.error_prev_, term_proportional, initial.d_filter_output_,
        initial.integral_, initial.output_, 0.0f
    };
    status_ = {};

    // 成功初始化仍保留粘滞故障，只有 reset 按配置有效性重设。
    return true;
}

}
