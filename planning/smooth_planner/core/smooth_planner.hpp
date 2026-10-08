#pragma once

#include "planning/smooth_planner/core/contracts/state.hpp"
#include "signal/ramp/core/ramp.hpp"
#include "signal/lpf/core/lpf.hpp"

// ctlkit —— 嵌入式实时控制原语（上游库）
// 来源：cyclotron/foc 的 foc::algo::SmoothPlanner（复用搬运自 lunokhod/actuator/wheel）
// 行为契约：docs/public/spec/smooth_planner.md
// 二阶轨迹规划：Ramp（梯形限速）+ 两级 LPF（S 曲线圆角）
// set_state：状态注入（bumpless transfer），对齐/模式切换时同步规划器到当前物理量

namespace ctl::planning::smooth_planner {

class SmoothPlanner {
public:
    SmoothPlanner(float max_rate, float Tf) : ramp_(max_rate), f1_(Tf), f2_(Tf) {}
    float calc(float cmd, float dt) {
        float ramped = ramp_.calc(cmd, dt);
        return f2_.calc(f1_.calc(ramped, dt), dt);
    }
    void reset() { ramp_.reset(); f1_.reset(); f2_.reset(); }
    // 状态注入（bumpless transfer）：ramp/f1/f2 三层状态统一置 x，后续 calc 从 x 连续起步
    void set_state(float x) { ramp_.set_state(x); f1_.set_state(x); f2_.set_state(x); }

    void set_state(const State &state) {
        ramp_.set_state(state.ramp_);
        f1_.set_state(state.filter_first_);
        f2_.set_state(state.filter_second_);
    }

    [[nodiscard]] float get_max_rate() const { return ramp_.get_max_rate(); }
    [[nodiscard]] float get_time_constant() const { return f1_.get_time_constant(); }
    [[nodiscard]] State get_state() const {
        return {ramp_.get_state(), f1_.get_state(), f2_.get_state()};
    }
private:
    signal::ramp::Ramp ramp_;
    signal::lpf::LPF f1_, f2_;
};


}  // namespace ctl::planning::smooth_planner
