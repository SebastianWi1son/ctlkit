#pragma once

// ctlkit —— 嵌入式实时控制原语（上游库）
// 来源：cyclotron/foc 的 foc::algo::LPF（复用搬运自 lunokhod/actuator/wheel）
// 行为契约：docs/public/spec/lpf.md
// 一阶低通滤波器：alpha = dt/(Tf+dt)；Tf=0 → 直通（0=disabled 语义）
// 注意：内部无 dt 守卫，由调用方保证 dt > 0

namespace ctl::signal::lpf {

namespace detail {

// Internal, not part of the public contract. The two weights of one step depend only on Tf and
// dt, so a caller that keeps them while dt stays the same gets the same bits as LPF::calc.
struct Coefficients {
    float alpha_ = 0.0f;  // dt / (Tf + dt)
    float keep_ = 0.0f;   // 1 - alpha_
};

[[nodiscard]] inline Coefficients coefficients(float time_constant, float dt) {
    const float alpha = dt / (time_constant + dt);
    return {alpha, 1.0f - alpha};
}

[[nodiscard]] inline float step(const Coefficients &coefficients, float raw, float previous) {
    return coefficients.alpha_ * raw + coefficients.keep_ * previous;
}

}  // namespace detail

class LPF {
public:
    LPF(float Tf) : Tf_(Tf), prev_(0.0f) {}
    float calc(float raw, float dt) {
        prev_ = detail::step(detail::coefficients(Tf_, dt), raw, prev_);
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
