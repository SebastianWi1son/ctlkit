#pragma once

// ctlkit —— 嵌入式实时控制原语（上游库）
// 来源：cyclotron/foc 的 foc::algo::Ramp（复用搬运自 lunokhod/actuator/wheel）
// 行为契约：docs/public/spec/ramp.md
// 斜率限制器：每帧 clamp 到 [prev ± max_rate·dt]
// ⚠ max_rate=0 → step=0 → 输出冻结在 prev_（不是直通）。0 语义见 docs/public/spec/ramp.md：
//    Ramp 层 0 = 冻结（本组件语义）；PID 层 “0 = 关闭斜坡” 在计算阶段直接旁路，两层不串

namespace ctl::signal::ramp {

class Ramp {
public:
    Ramp(float max_rate) : max_rate_(max_rate), prev_(0.0f) {}

    float calc(float cmd, float dt) {
        float step = max_rate_ * dt;
        float out = cmd;
        if (cmd > prev_ + step) { out = prev_ + step; }
        else if (cmd < prev_ - step) { out = prev_ - step; }
        prev_ = out;    // Every accepted calculation advances the history.
        return out;
    }

    void reset() { prev_ = 0.0f; }

    // 状态注入（bumpless transfer）：prev_ = x，后续 calc 从 x 连续起步
    void set_state(float x) { prev_ = x; }

    [[nodiscard]] float get_max_rate() const { return max_rate_; }
    [[nodiscard]] float get_state() const { return prev_; }
private:
    float max_rate_;
    float prev_;
};


}  // namespace ctl::signal::ramp
