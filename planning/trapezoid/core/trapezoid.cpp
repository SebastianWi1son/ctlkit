#include "trapezoid.hpp"
#include "plan/profile_construction.hpp"
#include "evaluate/phase_reference.hpp"

namespace ctl::planning::trapezoid {

RateTrapezoidProfile RateTrapezoidPlanner::plan_trajectory(float start, float target,
                                             const RateTrapezoidConstrains &constrains,
                                             float start_rate) {

    const float span_target = target - start;
    if (span_target == 0.0f && start_rate == 0.0f) {
        RateTrapezoidProfile profile;
        profile.target_ = target;
        for (auto &phase : profile.phase_) {
            phase.phase_start_.value_ = start;
        }
        return profile;
    }

    const auto solution = detail::calculate_plan(start, target, start_rate, constrains);
    const float accel = solution.direction_ * constrains.max_accel_;

    return detail::construct_profile(target, {start, start_rate, accel}, solution.timing_);
}

ReferenceState RateTrapezoidPlanner::reference_at(const RateTrapezoidProfile &profile, float elapsed) {
    if (elapsed >= profile.duration_) { return {profile.target_, 0.0f, 0.0f}; }
    for (unsigned int i = 0; i < 2; ++i) {
        const auto &phase = profile.phase_[i];
        if (elapsed < phase.duration_) {
            return elapsed == 0.0f ? phase.phase_start_
                : detail::evaluate_phase_reference(phase, elapsed);
        }
        elapsed -= phase.duration_;
    }
    return elapsed == 0.0f ? profile.phase_[2].phase_start_
        : detail::evaluate_phase_reference(profile.phase_[2], elapsed);
}


} // namespace ctl::planning::trapezoid
