#pragma once

namespace ctl::pid {


enum class PeriodAction {
    substitute,
    reject,
};

struct PeriodPolicy {
    static constexpr float dt_min_supported = 1e-9f;
    static constexpr float dt_max_supported = 0.5f;

    float dt_min_ = dt_min_supported;
    float dt_max_ = dt_max_supported;
    float dt_fallback_ = 0.001;
    PeriodAction action_ = PeriodAction::substitute;
};


}