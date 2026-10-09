#pragma once

#include "common/numeric_predicates.hpp"
#include "pid/core/contracts/configuration.hpp"
#include "pid/solver/contracts/error.hpp"

#include <cmath>

namespace ctl::pid::check {

[[nodiscard]] inline bool gains_valid(const Gains &gains) {
    return std::isfinite(gains.kp_)
        && std::isfinite(gains.ki_)
        && std::isfinite(gains.kd_);
}

[[nodiscard]] inline bool range_valid(const LimitRange &range) {
    if (!std::isfinite(range.lower_) || !std::isfinite(range.upper_)) { return false; }
    return !range.enabled_ || (range.lower_ <= 0.0f && range.upper_ >= 0.0f);
}

[[nodiscard]] inline bool separation_valid(const Tunings &tunings) {
    if (!std::isfinite(tunings.thresh_i_sep_) || !std::isfinite(tunings.thresh_i_resume_)
        || tunings.thresh_i_resume_ < 0.0f) { return false; }
    return !tunings.i_sep_hysteresis_ || tunings.thresh_i_resume_ < tunings.thresh_i_sep_;
}

[[nodiscard]] inline Error validate_configuration(const Config &configuration) {
    const auto &limits = configuration.limits_;
    const auto &tunings = configuration.tunings_;

    return gains_valid(configuration.gains_)
        && range_valid(limits.out_range_)
        && range_valid(limits.i_range_)
        && separation_valid(tunings)
        && std::isfinite(tunings.max_rate_out_)
        && std::isfinite(tunings.d_filter_Tf_)
        && tunings.d_filter_Tf_ >= 0.0f
        && std::isfinite(tunings.back_calculation_Tt_)
        && tunings.back_calculation_Tt_ >= 0.0f
        ? Error::none : Error::invalid_configuration;
}

}
