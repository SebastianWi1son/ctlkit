#pragma once

#include "reference_state.hpp"

namespace ctl::planning::trapezoid {

struct Phase {
    ReferenceState phase_start_;
    float duration_ = 0.0f;
};


// Calculation result, not running history
struct RateTrapezoidProfile {
    Phase phase_[3]{};
    float target_ = 0.0f;
    float duration_ = 0.0f;
};

} // namespace ctl::planning::trapezoid
