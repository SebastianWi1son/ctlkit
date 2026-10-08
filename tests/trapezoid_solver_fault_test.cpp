#include <planning/trapezoid/core/planner.hpp>
#include <planning/trapezoid/solver/trapezoid_solver.hpp>
#include <cmath>
#include <limits>

namespace tp = ctl::planning::trapezoid;

// Link-time prescribed faulty planner: all inputs are independently fixed.
// These outputs classify corruption; they are not a second numerical oracle.
namespace ctl::planning::trapezoid {
RateTrapezoidProfile RateTrapezoidPlanner::plan_trajectory(float start, float target,
    const RateTrapezoidConstrains &constraints, float rate) {
    (void)start;
    (void)constraints;
    (void)rate;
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

ReferenceState RateTrapezoidPlanner::reference_at(const RateTrapezoidProfile &profile, float elapsed) {
    if (profile.target_ == 2) {
#if FAULT_KIND == 0
        return {std::numeric_limits<float>::quiet_NaN(), 0, 0};
#elif FAULT_KIND == 1
        return {0, 3, 0}; // rate > configured 2.
#elif FAULT_KIND == 2
        return {0, 0, 2}; // accel > configured 1.
#elif FAULT_KIND == 6
        return {0, std::numeric_limits<float>::quiet_NaN(), 0};
#elif FAULT_KIND == 7
        return {0, 0, std::numeric_limits<float>::quiet_NaN()};
#else
        return {0, 0, 0};
#endif
    }
    // A fixed dyadic acceleration segment, x=t^2/2 and v=t, t<=2.
    return {0.5f * elapsed * elapsed, elapsed, 1};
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
    const auto result = solver.solve(2, dt);
    if (result.error_ != tp::SolverError::numerical_failure || !same(result.state_, held)
        || !same(solver.get_state(), held) || result.finished_) { return 1; }
    const auto recovered = solver.solve(4, 0.5f);
    const auto control = omitted.solve(4, 0.5f);
    return recovered.error_ == tp::SolverError::none && control.error_ == tp::SolverError::none
        && same(recovered.state_, control.state_) && recovered.finished_ == control.finished_ ? 0 : 1;
}
