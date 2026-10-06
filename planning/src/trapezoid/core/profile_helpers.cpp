#include "profile_helpers.hpp"
#include "planning/trapezoid/core/math.hpp"

#include <cmath>

namespace ctl::planning::trapezoid::detail {

float calculate_direction(float span_target, float start_rate, const RateTrapezoidConstrains &constrains) {
    const float accel_stop = (start_rate > 0.0f) ? -constrains.max_accel_ : constrains.max_accel_;
    const float span_stop = math::span(math::RateChange{start_rate, 0.0f}, accel_stop);

    const float direction = (span_target >= span_stop) ? 1.0f : -1.0f;
    return direction;
}

// Span and start_rate use the selected planning direction.
PhaseTiming calculate_phase_timing(float span_directed, float start_rate,
                                   const RateTrapezoidConstrains &constrains) {
    const float max_rate = constrains.max_rate_;
    const float max_accel = constrains.max_accel_;
    const float initial_span_brake = math::span(math::RateChange{std::fabs(start_rate), 0.0f}, -max_accel);
    const float span_full_rate = math::span(math::RateChange{start_rate, max_rate}, max_accel)
                               + math::span(math::RateChange{max_rate, 0.0f}, -max_accel);

    float peak_rate = max_rate;
    float cruise_time = 0.0f;
    if (span_directed < span_full_rate) {
        peak_rate = std::sqrt(max_accel * (span_directed + initial_span_brake));
    } else {
        cruise_time = math::duration(span_directed - span_full_rate, max_rate);
    }

    return {
        math::duration(math::RateChange{start_rate, peak_rate}, max_accel),
        cruise_time,
        math::duration(math::RateChange{peak_rate, 0.0f}, -max_accel)
    };
}

// elapsed is measured from this phase's start.
ReferenceState evaluate_phase_reference(const Phase &phase, float elapsed) {
    const auto &start = phase.phase_start_;
    return {
        start.value_ + math::span(start.rate_, start.accel_, elapsed),
        math::rate_at(start.rate_, start.accel_, elapsed),
        start.accel_
    };
}

namespace {

Phase construct_next_phase(const Phase &previous, float next_accel, float duration) {
    auto phase_start = evaluate_phase_reference(previous, previous.duration_);
    phase_start.accel_ = next_accel;
    return {phase_start, duration};
}

} // namespace

// Assemble the profile from its first reference and phase timing.
RateTrapezoidProfile construct_profile(float target,
                                       const ReferenceState &first_phase_start,
                                       const PhaseTiming &timing) {
    RateTrapezoidProfile profile;
    profile.target_ = target;
    profile.phase_[0] = {first_phase_start, timing.accel_time_};
    profile.phase_[1] = construct_next_phase(profile.phase_[0], 0.0f, timing.cruise_time_);
    profile.phase_[2] = construct_next_phase(profile.phase_[1], -first_phase_start.accel_, timing.brake_time_);
    profile.duration_ = timing.accel_time_ + timing.cruise_time_ + timing.brake_time_;
    return profile;
}


} // namespace ctl::planning::trapezoid::detail
