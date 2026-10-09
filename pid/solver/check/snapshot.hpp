#pragma once

#include "pid/solver/contracts/snapshot.hpp"
#include "pid/solver/check/configuration.hpp"
#include "pid/solver/check/period.hpp"
#include "pid/core/math/limits.hpp"

#include <cmath>
#include <initializer_list>

namespace ctl::pid::check {

// Finite values are validated separately. Signed zero is significant in checkpoints.
[[nodiscard]] inline bool same_float(float first, float second) {
    return first == second && (first != 0.0f || std::signbit(first) == std::signbit(second));
}

[[nodiscard]] inline bool same_range(const LimitRange &first, const LimitRange &second) {
    return first.enabled_ == second.enabled_ && same_float(first.lower_, second.lower_)
        && same_float(first.upper_, second.upper_);
}

[[nodiscard]] inline bool same_tunings(const Tunings &first, const Tunings &second) {
    return same_float(first.thresh_i_sep_, second.thresh_i_sep_)
        && same_float(first.max_rate_out_, second.max_rate_out_)
        && same_float(first.d_filter_Tf_, second.d_filter_Tf_)
        && first.conditional_integration_ == second.conditional_integration_
        && same_float(first.thresh_i_resume_, second.thresh_i_resume_)
        && first.i_sep_hysteresis_ == second.i_sep_hysteresis_
        && same_float(first.back_calculation_Tt_, second.back_calculation_Tt_);
}

[[nodiscard]] inline bool same_period_policy(const PeriodPolicy &first, const PeriodPolicy &second) {
    return same_float(first.dt_min_, second.dt_min_) && same_float(first.dt_max_, second.dt_max_)
        && same_float(first.dt_fallback_, second.dt_fallback_) && first.action_ == second.action_;
}

[[nodiscard]] inline bool validate_snapshot(const Snapshot &snapshot, const Config &configuration,
                                          const PeriodPolicy &period_policy) {
    if (snapshot.version_ != Snapshot::version_supported
        || validate_configuration(snapshot.configuration_) != Error::none
        || validate_period_policy(snapshot.period_policy_) != Error::none) { return false; }
    const auto &saved = snapshot.configuration_;
    if (!same_range(saved.limits_.out_range_, configuration.limits_.out_range_)
        || !same_range(saved.limits_.i_range_, configuration.limits_.i_range_)
        || !same_tunings(saved.tunings_, configuration.tunings_)
        || !same_period_policy(snapshot.period_policy_, period_policy)) { return false; }

    const auto &history = snapshot.history_;
    const auto &state = snapshot.state_;
    const auto &status = snapshot.status_;
    for (float value : {history.integral_, history.error_previous_, history.measure_previous_,
                       history.output_derivative_, history.output_previous_, state.error_, state.p_term_,
                       state.d_term_, state.integral_, state.output_, state.ff_term_}) {
        if (!std::isfinite(value)) { return false; }
    }
    if (!same_float(history.error_previous_, state.error_)
        || !same_float(history.output_derivative_, state.d_term_)
        || !same_float(history.output_previous_, state.output_)) { return false; }
    if (detail::clamp_value(history.integral_, saved.limits_.i_range_) != history.integral_
        || detail::clamp_value(state.integral_, saved.limits_.i_range_) != state.integral_
        || detail::clamp_value(state.output_, saved.limits_.out_range_) != state.output_) { return false; }

    if (status.tracking_) {
        if (status.i_frozen_ || status.i_blocked_ || status.i_saturated_ || status.out_saturated_) { return false; }
    } else if (history.integral_frozen_ != status.i_frozen_) { return false; }
    if (history.integral_frozen_ && saved.tunings_.thresh_i_sep_ <= 0.0f) { return false; }
    if ((status.i_frozen_ && (status.i_blocked_ || status.i_saturated_))
        || (status.i_blocked_ && status.i_saturated_)
        || (status.i_blocked_ && !saved.tunings_.conditional_integration_)
        || (status.i_saturated_ && !saved.limits_.i_range_.enabled_)
        || (status.out_saturated_ && !saved.limits_.out_range_.enabled_)
        || (status.dt_rejected_ && snapshot.period_policy_.action_ != PeriodAction::substitute)) { return false; }
    return true;
}

}
