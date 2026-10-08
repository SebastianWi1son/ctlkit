#include "planning/trapezoid/solver/solve/plan.hpp"
#include "planning/trapezoid/core/planner.hpp"
#include "planning/trapezoid/core/plan/profile_construction.hpp"
#include "planning/trapezoid/solver/check/plan_numerics.hpp"
#include "planning/trapezoid/solver/check/profile.hpp"
#include "planning/trapezoid/solver/check/evaluate_numerics.hpp"

#include <cmath>

namespace ctl::planning::trapezoid::detail {

PlanCandidate make_plan_candidate(float value_start, float value_target,
                                 const RateTrapezoidConstrains &constraints,
                                 float rate_start, BrakingPolicy policy) {
    PlanCandidate candidate;

    if (policy == BrakingPolicy::bypass && rate_start != 0.0f) {
        // 复用 core 的共同残差计算，将无法表示的判断交付为错误。
        const float residual = calculate_stop_residual(value_start, value_target,
                                                       rate_start, constraints.max_accel_);
        const float span_target = value_target - value_start;
        if (!std::isfinite(residual)
            || !std::isfinite(span_target)) { return candidate; }

        const float direction = rate_start > 0.0f ? 1.0f : -1.0f;
        if (direction * span_target >= 0.0f && direction * residual < 0.0f) {
            candidate.mode_ = TargetMode::bypassed;
            candidate.issue_ = TargetIssue::insufficient_braking_span;
            candidate.error_ = SolverError::none;
            return candidate;
        }
    }

    if (check::validate_plan_base_numerics(value_start, value_target, constraints,
        rate_start) != SolverError::none) { return candidate; }

    if (check::validate_plan_timing_numerics(value_start, value_target, constraints,
        rate_start) != SolverError::none) { return candidate; }

    candidate.profile_ = RateTrapezoidPlanner::plan_trajectory(value_start, value_target,
                                                             constraints, rate_start);

    if (check::validate_profile_structure(candidate.profile_)
        != SolverError::none) { return candidate; }

    // 构造后续阶段时，core 会求前两个阶段的终点。
    // 零时长阶段保持与 core 一致，跳过未执行的求值。
    for (unsigned int index = 0; index < 2; ++index) {
        const auto &phase = candidate.profile_.phase_[index];
        if (phase.duration_ != 0.0f
            && check::validate_phase_evaluation_numerics(phase, phase.duration_)
                != SolverError::none) { return candidate; }
    }

    candidate.error_ = SolverError::none;
    return candidate;
}

}
