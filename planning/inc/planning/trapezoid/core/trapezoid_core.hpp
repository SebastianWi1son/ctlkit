#pragma once

namespace ctl::planning::trapezoid {


struct ReferenceState {
    float value_ = 0.0f;
    float rate_ = 0.0f;
    float accel_ = 0.0f;
};

struct RateTrapezoidConstrains {
    float max_rate_ = 0.0f;
    float max_accel_ = 0.0f;
};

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

class RateTrapezoidCore {
public:
    // Starts and finishes at zero rate.
    [[nodiscard]] static RateTrapezoidProfile plan(float start, float target, const RateTrapezoidConstrains &constrains);
    // Finishes at zero rate; acceleration may jump.
    // Requires finite inputs, positive limits and representable arithmetic.
    // Initial rate must be within the rate limit and allow braking to the target.
    // Equal start and target require zero start_rate.
    [[nodiscard]] static RateTrapezoidProfile plan(float start, float target, const RateTrapezoidConstrains &constrains, float start_rate);
    // elapsed must be finite and nonnegative.
    [[nodiscard]] static ReferenceState evaluate(const RateTrapezoidProfile &profile, float elapsed);
};


}
