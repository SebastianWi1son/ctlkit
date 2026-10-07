#pragma once

// ctlkit —— 嵌入式实时控制原语（上游库）
// PID 支撑类型（配置 / 每拍端口 / 观测记录）：与类定义分离，下游读类型不必翻类实现
// 行为契约：docs/public/spec/pid.md
//
// 命名与冻结：对外数据记录（配置 / 端口 / 观测）字段沿用尾下划线；
// 自 v0.1.0 起字段名与语义**冻结** —— 只增不改，破坏进 major（见 README「兼容政策」）。

namespace ctl::pid {


// --- 配置（构造期一次注入；构造后只有 gains_ 可在线上改（PID::set_gains），其余字段不可变）---
struct Gains {
    float kp_ = 0.0f;
    float ki_ = 0.0f;
    float kd_ = 0.0f;
};

enum class LimitMode {
    unlimited,
    zero
};

struct LimitRange {
    bool enabled_ = false;
    float lower_ = 0.0f;
    float upper_ = 0.0f;
};

struct Limits {
    LimitRange out_range_;
    LimitRange i_range_;
};

struct Tunings {
    float thresh_i_sep_ = 0.0f;
    float max_rate_out_ = 0.0f; // Nonpositive disables the PID output ramp.
    float d_filter_Tf_ = 0.0f;
    bool conditional_integration_ = false; // Reject increments into a limited output direction.
};

struct Config {
    Gains gains_;
    Limits limits_;
    Tunings tunings_;

    // Named setters preserve Config as a C++17 aggregate.
    // Numeric zero fixes the range at zero; LimitMode::unlimited disables it.
    Config &kp(float v)           { gains_.kp_ = v;             return *this; }
    Config &ki(float v)           { gains_.ki_ = v;             return *this; }
    Config &kd(float v)           { gains_.kd_ = v;             return *this; }
    Config &out_range(float magnitude) {
        return out_range(-magnitude, magnitude);
    }
    Config &out_range(float lower, float upper) {
        limits_.out_range_ = {true, lower, upper};
        return *this;
    }
    Config &out_range(LimitMode mode) {
        if (mode == LimitMode::zero) { return out_range(0.0f, 0.0f); }
        if (mode == LimitMode::unlimited) {
            limits_.out_range_ = {};
            return *this;
        }
        // Preserve an invalid mode as invalid configuration.
        return out_range(1.0f, -1.0f);
    }
    Config &i_range(float magnitude) {
        return i_range(-magnitude, magnitude);
    }
    Config &i_range(float lower, float upper) {
        limits_.i_range_ = {true, lower, upper};
        return *this;
    }
    Config &i_range(LimitMode mode) {
        if (mode == LimitMode::zero) { return i_range(0.0f, 0.0f); }
        if (mode == LimitMode::unlimited) {
            limits_.i_range_ = {};
            return *this;
        }
        // Preserve an invalid mode as invalid configuration.
        return i_range(1.0f, -1.0f);
    }
    Config &thresh_i_sep(float v) { tunings_.thresh_i_sep_ = v; return *this; }
    Config &max_rate_out(float v) { tunings_.max_rate_out_ = v; return *this; }
    Config &d_filter_Tf(float v)  { tunings_.d_filter_Tf_ = v;  return *this; }
    Config &conditional_integration(bool v) { tunings_.conditional_integration_ = v; return *this; }
};

// --- 每拍端口（模块 5 起；calc 签名冻结，新特性只往这里加字段）---
// All ports are optional: no external derivative or limit feedback by default.
struct Ports {
    const float *meas_dot_ = nullptr;   // external derivative source injection（外部微分：观测器提供，量纲/符号 = d(measure)/dt）
    bool limit_pos_ = false;           // Increasing output is limited downstream.
    bool limit_neg_ = false;           // Decreasing output is limited downstream.

    float feedforward_ = 0.0f;
};

// --- 观测记录：数值快照 ---
struct State {
    float error_ = 0.0f;
    float p_term_ = 0.0f;
    float d_term_ = 0.0f;
    float integral_ = 0.0f;
    float output_ = 0.0f;
    float ff_term_ = 0.0f;
};

// 本拍瞬态布尔量（A 方案）：粘滞的 input_fault 不在此，见 PID::input_fault()
struct Status {
    bool out_saturated_ = false;            // is_out_limited
    bool i_saturated_ = false;              // 被采纳的积分值真被限幅器削过（分离冻结不算 —— TODO T3）
    bool i_frozen_ = false;                 // 本拍因积分分离而冻结（|error| > thresh_i_sep_）：候选值被丢弃、积分未更新
    bool dt_rejected_ = false;              // 本拍 dt 非法（< 1e-9 或 > 0.5，含 <= 0）已被替换为 1ms（TODO T2）
    bool i_blocked_ = false;                // This tick's increment was rejected by conditional integration.
};

struct InitialState {
    float error_prev_ = 0.0f;
    float measure_prev_ = 0.0f;
    float integral_ = 0.0f;
    float d_filter_output_ = 0.0f;
    float output_ = 0.0f;
};


}  // namespace ctl::pid
