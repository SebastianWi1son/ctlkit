#include "planner.hpp"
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

    const float direction = detail::calculate_direction(span_target, start_rate, constrains);
    const auto timing = detail::calculate_phase_timing(span_target * direction, start_rate * direction, constrains);
    const float accel = direction * constrains.max_accel_;

    return detail::construct_profile(target, {start, start_rate, accel}, timing);
}

ReferenceState RateTrapezoidPlanner::reference_at(const RateTrapezoidProfile &profile, float elapsed) {
    if (elapsed >= profile.duration_) {
        return {profile.target_, 0.0f, 0.0f};
    }
    for (unsigned int i = 0; i < 2; ++i) {
        const auto &phase = profile.phase_[i];
        if (elapsed < phase.duration_) { return detail::evaluate_phase_reference(phase, elapsed); }
        elapsed -= phase.duration_;
    }
    return detail::evaluate_phase_reference(profile.phase_[2], elapsed);
}


} // namespace ctl::planning::trapezoid
