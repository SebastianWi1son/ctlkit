#include <planning/trapezoid/core/planner.hpp>
#include <planning/trapezoid/solver/trapezoid_solver.hpp>
#include <cmath>
#include <limits>

// Keep real residual/timing math; inject at reused solution/construction seams.
#define calculate_plan calculate_plan_reference
#define construct_profile construct_profile_reference
#include <planning/trapezoid/core/plan/profile_construction.cpp>
#undef construct_profile
#undef calculate_plan

#include <planning/trapezoid/solver/check/evaluate_numerics.hpp>
// Keep the arithmetic status independent of prescribed corrupt output.
#define validate_profile_evaluation_numerics validate_profile_evaluation_numerics_reference
#include <planning/trapezoid/solver/check/evaluate_numerics.cpp>
#undef validate_profile_evaluation_numerics

namespace tp = ctl::planning::trapezoid;

// Link-time prescribed faulty construction/evaluation: independently fixed inputs.
// These outputs classify corruption; they are not a second numerical oracle.
namespace ctl::planning::trapezoid::detail {
PlanSolution calculate_plan(float start, float target, float rate,
    const RateTrapezoidConstrains &constraints) {
    auto solution = calculate_plan_reference(start, target, rate, constraints);
#if FAULT_KIND == 8
    if (target == 2) { solution.numerics_valid_ = false; }
#endif
    return solution;
}

RateTrapezoidProfile construct_profile(float target, const ReferenceState &start,
    const PhaseTiming &timing) {
    (void)start;
    (void)timing;
    RateTrapezoidProfile profile;
    profile.target_ = target;
    profile.duration_ = 4;
    profile.phase_[0] = {{0, 0, 1}, 2};
    profile.phase_[1] = {{2, 2, 0}, 0};
    profile.phase_[2] = {{2, 2, -1}, 2};
    if (target == 2) {
#if FAULT_KIND == 3
        profile.duration_ = 3; // Stored total disagrees with 2+0+2.
#elif FAULT_KIND == 4
        // Finite fields; constructing phase 1 evaluates 2*FLT_MAX.
        profile.phase_[0] = {{0, 2, 0}, std::numeric_limits<float>::max()};
        profile.phase_[1] = {{0, 0, 0}, 0};
        profile.phase_[2] = {{0, 0, 0}, 0};
        profile.duration_ = std::numeric_limits<float>::max();
#elif FAULT_KIND == 5
        // The first two phases are skipped; only the actual query overflows.
        profile.phase_[0] = {{0, 0, 0}, 0};
        profile.phase_[1] = {{0, 0, 0}, 0};
        profile.phase_[2] = {{0, 2, 1}, std::numeric_limits<float>::max()};
        profile.duration_ = std::numeric_limits<float>::max();
#endif
    }
    return profile;
}

} // namespace ctl::planning::trapezoid::detail

namespace ctl::planning::trapezoid::check {
SolverError validate_profile_evaluation_numerics(const RateTrapezoidProfile &profile,
    float elapsed, ReferenceState *output) {
    ReferenceState reference;
    const auto error = validate_profile_evaluation_numerics_reference(profile, elapsed, &reference);
#if FAULT_KIND == 9 || FAULT_KIND == 10
    if (profile.target_ == 4 && elapsed == 1.25f) {
        if (output) { *output = {0, FAULT_KIND == 9 ? 0.0f : 3.0f, 0}; }
        return FAULT_KIND == 9 ? SolverError::numerical_failure : SolverError::none;
    }
#endif
    if (profile.target_ == 2) {
#if FAULT_KIND == 0
        reference = {std::numeric_limits<float>::quiet_NaN(), 0, 0};
#elif FAULT_KIND == 1
        reference = {0, 3, 0}; // rate > configured 2.
#elif FAULT_KIND == 2
        reference = {0, 0, 2}; // accel > configured 1.
#elif FAULT_KIND == 6
        reference = {0, std::numeric_limits<float>::quiet_NaN(), 0};
#elif FAULT_KIND == 7
        reference = {0, 0, std::numeric_limits<float>::quiet_NaN()};
#else
        reference = {0, 0, 0};
#endif
    }
    if (output) { *output = reference; }
    return error;
}
}

bool same(const tp::ReferenceState &left, const tp::ReferenceState &right) {
    return left.value_ == right.value_ && left.rate_ == right.rate_ && left.accel_ == right.accel_;
}

int main() {
    tp::RateTrapezoidSolver solver({2, 1});
    if (solver.initialize(0) != tp::SolverError::none) { return 2; }
    if (solver.solve(4, 1).error_ != tp::SolverError::none) { return 2; }
    auto omitted = solver;
    const auto held = solver.get_state();
#if FAULT_KIND == 5
    const float dt = std::numeric_limits<float>::max() / 2;
#else
    const float dt = 0.25f;
#endif
#if FAULT_KIND == 9 || FAULT_KIND == 10
    const auto result = solver.solve(4, dt);
#else
    const auto result = solver.solve(2, dt);
#endif
    if (result.error_ != tp::SolverError::numerical_failure || !same(result.state_, held)
        || !same(solver.get_state(), held) || result.finished_) { return 1; }
    const auto recovered = solver.solve(4, 0.5f);
    const auto control = omitted.solve(4, 0.5f);
    return recovered.error_ == tp::SolverError::none && control.error_ == tp::SolverError::none
        && same(recovered.state_, control.state_) && recovered.finished_ == control.finished_ ? 0 : 1;
}
