#pragma once

namespace ctl::planning::trapezoid {

struct ReferenceState {
    float value_ = 0.0f;
    float rate_ = 0.0f;
    float accel_ = 0.0f;
};

} // namespace ctl::planning::trapezoid
