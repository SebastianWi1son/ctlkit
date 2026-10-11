#pragma once

#include "contracts/constraints.hpp"
#include "contracts/profile.hpp"

namespace ctl::planning::trapezoid {

class RateTrapezoidPlanner {
public:
    // Finishes at zero rate; target crossing is allowed and acceleration may jump.
    // Requires finite inputs, positive limits and representable arithmetic.
    // Initial rate must be within the rate limit.
    [[nodiscard]] static RateTrapezoidProfile plan_trajectory(float start, float target, const RateTrapezoidConstrains &constrains, float start_rate = 0.0f);
    // elapsed must be finite and nonnegative.
    [[nodiscard]] static ReferenceState reference_at(const RateTrapezoidProfile &profile, float elapsed);
};

} // namespace ctl::planning::trapezoid
