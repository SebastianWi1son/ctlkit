#pragma once

namespace ctl::planning::smooth_planner {

// Exact runtime snapshot of the three stages; configuration is separate.
struct State {
    float ramp_ = 0.0f;
    float filter_first_ = 0.0f;
    float filter_second_ = 0.0f;
};

} // namespace ctl::planning::smooth_planner
