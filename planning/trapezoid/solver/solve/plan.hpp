#pragma once

#include "planning/trapezoid/core/contracts/constraints.hpp"
#include "planning/trapezoid/solver/contracts/policy.hpp"
#include "planning/trapezoid/solver/contracts/result.hpp"

namespace ctl::planning::trapezoid::detail {

struct PlanCandidate {
    RateTrapezoidProfile profile_;
    TargetMode mode_ = TargetMode::planned;
    TargetIssue issue_ = TargetIssue::none;
    SolverError error_ = SolverError::numerical_failure;
};

// 调用前要求约束、策略、起始参考和目标已经检查。
[[nodiscard]] PlanCandidate make_plan_candidate(float value_start, float value_target,
                                                const RateTrapezoidConstrains &constraints,
                                                float rate_start, BrakingPolicy policy);

}
