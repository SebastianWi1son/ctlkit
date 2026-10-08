#pragma once

#include <cmath>

// ctlkit —— 嵌入式实时控制原语（上游库）
// 来源：cyclotron/foc 的 foc::algo::Deadzone（其自身复用搬运自 lunokhod）
// 行为契约：docs/public/spec/deadzone.md
// 抛物线软死区：|e| < range 时按 e·(|e|/range) 衰减（0 处增益 0，|e|=range 处连续）；
// 区外原样；range <= 0 时软分支恒不成立 → 天然直通，无除零。

namespace ctl::signal::deadzone {

class Deadzone {
public:
    Deadzone(float range = 0.0f, bool soft = true) : range_(range), soft_(soft) {}
    float calc(float error) const {
        float abs_error = std::fabs(error);
        if (abs_error < range_) { return soft_ ? (error * (abs_error / range_)) : 0.0f; }
        return error;
    }

    [[nodiscard]] float get_range() const { return range_; }
private:
    float range_;
    bool soft_;
};

}  // namespace ctl::signal::deadzone
