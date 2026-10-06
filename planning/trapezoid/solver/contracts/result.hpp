#pragma once

#include "planning/trapezoid/planner/contracts/profile.hpp"

namespace ctl::planning::trapezoid {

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


enum class SolverError {
    none,
    invalid_constraints,
    not_initialized,
    invalid_initial_state,
    invalid_target,
    invalid_dt,
    numerical_failure,
};


struct SolverResult {
    ReferenceState state_;
    SolverError error_;
    bool finished_;
};

} // namespace ctl::planning::trapezoid
