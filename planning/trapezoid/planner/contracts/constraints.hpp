#pragma once

namespace ctl::planning::trapezoid {

struct RateTrapezoidConstrains {
    float max_rate_ = 0.0f;
    float max_accel_ = 0.0f;
};

} // namespace ctl::planning::trapezoid
