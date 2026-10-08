#pragma once

// ctlkit —— 嵌入式实时控制原语（上游库）
// 来源：cyclotron/foc 的 foc::algo::LPF（复用搬运自 lunokhod/actuator/wheel）
// 行为契约：docs/public/spec/lpf.md
// 一阶低通滤波器：alpha = dt/(Tf+dt)；Tf=0 → 直通（0=disabled 语义）
// 注意：内部无 dt 守卫，由调用方保证 dt > 0

namespace ctl::signal::lpf {

class LPF {
public:
    LPF(float Tf) : Tf_(Tf), prev_(0.0f) {}
    float calc(float raw, float dt) {
        float alpha = dt / (Tf_ + dt);
        prev_ = alpha * raw + (1.0f - alpha) * prev_;
        return prev_;
    }
    void reset() { prev_ = 0.0f; }
    // 状态注入（bumpless transfer）：prev_ = x，后续 calc 从 x 连续起步
    void set_state(float x) { prev_ = x; }

    [[nodiscard]] float get_time_constant() const { return Tf_; }
    [[nodiscard]] float get_state() const { return prev_; }
private:
    float Tf_;
    float prev_;
};


}  // namespace ctl::signal::lpf
