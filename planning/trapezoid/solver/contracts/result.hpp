#pragma once

#include "planning/trapezoid/core/contracts/profile.hpp"
#include "planning/trapezoid/solver/contracts/error.hpp"

#include <limits>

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

    // 仅在 planned 模式下有效。
    RateTrapezoidProfile profile_;
};

struct SolverResult {
    ReferenceState state_ = {
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::quiet_NaN()
    };
    SolverError error_ = SolverError::not_initialized;
    bool finished_ = false;
    TargetMode mode_ = TargetMode::planned;
    TargetIssue issue_ = TargetIssue::none;
};

}
