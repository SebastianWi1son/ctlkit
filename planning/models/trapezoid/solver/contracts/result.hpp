#pragma once

#include "planning/models/trapezoid/planner/contracts/profile.hpp"
#include "error.hpp"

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

struct SolverResult {
    ReferenceState state_;
    SolverError error_;
    bool finished_;
};

} // namespace ctl::planning::trapezoid
