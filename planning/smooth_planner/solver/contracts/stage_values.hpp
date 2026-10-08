#pragma once

namespace ctl::planning::smooth_planner {

// Caller-supplied values; not a snapshot interface for SmoothPlanner.
struct StageValues {
    float ramp_;
    float filter_first_;
    float filter_second_;
};

} // namespace ctl::planning::smooth_planner
