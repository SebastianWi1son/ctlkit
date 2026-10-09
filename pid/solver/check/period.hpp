#pragma once

#include "common/numeric_predicates.hpp"
#include "pid/solver/contracts/error.hpp"
#include "pid/solver/contracts/period.hpp"

#include <cmath>
#include <limits>

namespace ctl::pid::check {

[[nodiscard]] inline Error validate_period_policy(const PeriodPolicy &policy) {
    const bool finite = std::isfinite(policy.dt_min_)
        && std::isfinite(policy.dt_max_)
        && std::isfinite(policy.dt_fallback_);
    if (!finite) { return Error::invalid_configuration; }

    const bool range_valid = policy.dt_min_ >= PeriodPolicy::dt_min_supported
        && policy.dt_max_ <= PeriodPolicy::dt_max_supported
        && policy.dt_min_ <= policy.dt_max_;
    const bool fallback_valid = policy.dt_fallback_ >= policy.dt_min_
        && policy.dt_fallback_ <= policy.dt_max_;
    const bool action_valid = policy.action_ == PeriodAction::substitute
        || policy.action_ == PeriodAction::reject;
    return range_valid && fallback_valid && action_valid
        ? Error::none : Error::invalid_configuration;
}

// Internal decision; only successful decisions provide an effective dt.
struct PeriodDecision {
    float dt_ = std::numeric_limits<float>::quiet_NaN();
    Error error_ = Error::invalid_dt;
    bool substituted_ = false;
};

// Requires validate_period_policy(policy) == Error::none.
[[nodiscard]] inline PeriodDecision resolve_period(float dt, const PeriodPolicy &policy) {
    if (!std::isfinite(dt)) { return {}; }
    if (dt >= policy.dt_min_ && dt <= policy.dt_max_) { return {dt, Error::none, false}; }
    if (policy.action_ == PeriodAction::substitute) { return {policy.dt_fallback_, Error::none, true}; }
    return {};
}

} // namespace ctl::pid::check