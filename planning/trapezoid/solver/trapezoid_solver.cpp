#include "planning/trapezoid/solver/trapezoid_solver.hpp"
#include "planning/trapezoid/solver/check/configuration.hpp"
#include "planning/trapezoid/solver/check/input.hpp"
#include "planning/trapezoid/solver/check/evaluate.hpp"
#include "planning/trapezoid/solver/check/evaluate_numerics.hpp"
#include "planning/trapezoid/solver/solve/plan.hpp"
#include "planning/trapezoid/solver/solve/time.hpp"

namespace ctl::planning::trapezoid {

RateTrapezoidSolver::RateTrapezoidSolver(const RateTrapezoidConstrains &constraints,
                                      BrakingPolicy policy)
    : constraints_(constraints), policy_(policy) {}

SolverError RateTrapezoidSolver::configuration_error() const {
    const auto error = check::validate_constraints(constraints_);
    if (error != SolverError::none) { return error; }
    return check::validate_policy(policy_);
}

SolverError RateTrapezoidSolver::initialize(float value, float rate) {
    const auto error_configuration = configuration_error();
    if (error_configuration != SolverError::none) { return error_configuration; }

    const auto error_initial = check::validate_initial_state(value, rate, constraints_);
    if (error_initial != SolverError::none) { return error_initial; }

    Runtime candidate;
    candidate.reference_ = {value, rate, 0.0f};
    candidate.initialized_ = true;
    runtime_ = candidate;
    return SolverError::none;
}

void RateTrapezoidSolver::reset() {
    runtime_ = {};
}

SolverResult RateTrapezoidSolver::reject_tick(SolverError error) const {
    return {runtime_.reference_, error, runtime_.finished_, runtime_.mode_, runtime_.issue_};
}

SolverError RateTrapezoidSolver::advance_runtime(Runtime &candidate, float dt) const {
    if (candidate.mode_ == TargetMode::bypassed) {
        // 旁路采用新的参考起点，不提供跳变过程的真实导数。
        candidate.reference_ = {candidate.target_, 0.0f, 0.0f};
        candidate.finished_ = true;
    } else {
        float elapsed;
        const auto error_time = detail::advance_elapsed(candidate.elapsed_,
            candidate.profile_.duration_, dt, elapsed);
        if (error_time != SolverError::none) { return error_time; }

        ReferenceState reference;
        if (check::validate_profile_evaluation_numerics(candidate.profile_, elapsed, &reference)
            != SolverError::none) { return SolverError::numerical_failure; }

        if (check::validate_reference_limits(reference, constraints_)
            != SolverError::none) { return SolverError::numerical_failure; }

        candidate.elapsed_ = elapsed;
        candidate.reference_ = reference;
        candidate.finished_ = elapsed >= candidate.profile_.duration_;
    }

    return SolverError::none;
}

SolverResult RateTrapezoidSolver::solve(float target, float dt) {
    const auto error_configuration = configuration_error();
    if (error_configuration != SolverError::none) { return reject_tick(error_configuration); }
    if (!runtime_.initialized_) { return reject_tick(SolverError::not_initialized); }

    const auto error_target = check::validate_target(target);
    if (error_target != SolverError::none) { return reject_tick(error_target); }

    const auto error_dt = check::validate_dt(dt);
    if (error_dt != SolverError::none) { return reject_tick(error_dt); }

    const bool target_changed = !runtime_.has_target_ || target != runtime_.target_;
    if (!target_changed) {
        const auto error_advance = advance_runtime(runtime_, dt);
        if (error_advance != SolverError::none) { return reject_tick(error_advance); }
        return {runtime_.reference_, SolverError::none,
            runtime_.finished_, runtime_.mode_, runtime_.issue_};
    }
    auto candidate = runtime_;

    const auto plan = detail::make_plan_candidate(candidate.reference_.value_, target,
        constraints_, candidate.reference_.rate_, policy_);
    if (plan.error_ != SolverError::none) { return reject_tick(plan.error_); }

    candidate.profile_ = plan.profile_;
    candidate.target_ = target;
    candidate.elapsed_ = 0.0f;
    candidate.has_target_ = true;
    candidate.finished_ = false;
    candidate.mode_ = plan.mode_;
    candidate.issue_ = plan.issue_;

    const auto error_advance = advance_runtime(candidate, dt);
    if (error_advance != SolverError::none) { return reject_tick(error_advance); }

    runtime_ = candidate;
    return {runtime_.reference_, SolverError::none,
            runtime_.finished_, runtime_.mode_, runtime_.issue_};
}

}
