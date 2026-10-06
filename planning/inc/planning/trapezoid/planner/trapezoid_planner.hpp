#pragma once

#include "planning/trapezoid/core/trapezoid_core.hpp"

namespace ctl::planning::trapezoid {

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
    TrajectoryState state_;
    PlannerError error_;
    bool finished_;
};

class TrapezoidPlanner {
public:
    explicit TrapezoidPlanner(const TrapezoidConstraints &constraints);
    [[nodiscard]] PlannerError initialize(float position, float velocity = 0.0f);
    [[nodiscard]] PlannerResult clac(float target_position, float dt);

private:
    
};

} // namespace ctl::planning::trapezoid
