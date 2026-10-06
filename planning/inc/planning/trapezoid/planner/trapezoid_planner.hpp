#pragma once

#include "planning/trapezoid/core/trapezoid_core.hpp"

namespace ctl::planning::trapezoid {


enum class BrakingPolicy {
    cross_and_return,
    bypass,
};

enum class TargetMode {
    planned,
    bypassed,
};

enum class TargetIssue {
    none,
    insufficient_braking_span,
};

struct TargetDecision {
    TargetMode mode_;
    TargetIssue issue_;
    float request_;

    // Valid only when mode_ is planned.
    RateTrapezoidProfile profile_;
};

// Requires valid core inputs and a declared policy value.
[[nodiscard]] TargetDecision decide_target(float start, float request,
                                           const RateTrapezoidConstrains &constraints,
                                           float start_rate, BrakingPolicy policy);

// Reserved upper-layer declarations; implementation is outside this batch.
enum class PlannerError {
    none,
    invalid_constraints,
    not_initialized,
    invalid_initial_state,
    invalid_target,
    invalid_dt,
    numerical_failure,
};

struct PlannerResult {
    ReferenceState state_;
    PlannerError error_;
    bool finished_;
};

class TrapezoidPlanner {
public:
    explicit TrapezoidPlanner(const RateTrapezoidConstrains &constraints);
    [[nodiscard]] PlannerError initialize(float position, float velocity = 0.0f);
    [[nodiscard]] PlannerResult clac(float target_position, float dt);

private:
    
};

} // namespace ctl::planning::trapezoid
