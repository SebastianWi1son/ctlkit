#include <cmath>
#include "pid/pid.hpp"

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#  error "PID numerical guards require finite-math assumptions to be disabled"
#endif

namespace ctl::pid {

bool PID::calc_integral_candidate(float error, float dt, float non_integral,
                                 const Ports *ports, IntegralResult &result) const {
    const float error_sum = error + error_prev_;
    const float delta_i = cfg_.gains_.ki_ * dt * 0.5f * error_sum;
    const float candidate = integral_ + delta_i;
    if (!std::isfinite(error_sum) || !std::isfinite(delta_i) || !std::isfinite(candidate)) { return false; }

    const float limited = constrainf(candidate, cfg_.limits_.i_range_);
    const bool accept = (cfg_.tunings_.thresh_i_sep_ <= 0.0f
        || fabs(error) <= cfg_.tunings_.thresh_i_sep_);

    bool blocked = false;
    if (accept && cfg_.tunings_.conditional_integration_) {
        bool limit_pos = ports != nullptr && ports->limit_pos_;
        bool limit_neg = ports != nullptr && ports->limit_neg_;

        // Include feedforward before considering this increment.
        const float base_output = non_integral + integral_;
        if (!std::isfinite(base_output)) { return false; }

        const LimitRange &range = cfg_.limits_.out_range_;
        if (range.enabled_) {
            limit_pos = limit_pos || base_output >= range.upper_;
            limit_neg = limit_neg || base_output <= range.lower_;
        }

        blocked = (limit_pos && delta_i > 0.0f)
               || (limit_neg && delta_i < 0.0f);
    }

    result.value_ = accept && !blocked ? limited : integral_;
    result.is_frozen_ = !accept;
    result.is_saturated_ = accept && !blocked && (limited != candidate);
    result.is_blocked_ = blocked;
    return true;
}

bool PID::calc_output_candidate(float requested, float dt, signal::ramp::Ramp &ramp,
                               float &output, bool &saturated) const {
    // Validate before clamping: saturation must not hide arithmetic overflow.
    if (!std::isfinite(requested)) { return false; }
    const float limited = constrainf(requested, cfg_.limits_.out_range_);
    output = limited;
    if (cfg_.tunings_.max_rate_out_ > 0.0f) {
        const float step = cfg_.tunings_.max_rate_out_ * dt;
        if (!std::isfinite(step) || !std::isfinite(last_output_ + step)
            || !std::isfinite(last_output_ - step)) { return false; }
        output = ramp.calc(limited, dt);
    } else {
        // Disabled means direct output, without artificial large-rate bounds.
        ramp.set_state(limited);
    }
    if (!std::isfinite(output)) { return false; }
    saturated = (limited != requested);
    return true;
}

bool PID::calc_derivative(float measure, float dt, const float *meas_dot,
                          signal::lpf::LPF &filter, float &term) const {
    float raw;
    if (meas_dot != nullptr) {
        raw = -cfg_.gains_.kd_ * (*meas_dot);
    } else {
        const float difference = measure - measure_prev_;
        const float factor = -cfg_.gains_.kd_ * (1.0f / dt);
        if (!std::isfinite(difference) || !std::isfinite(factor)) { return false; }
        raw = factor * difference;
    }
    if (!std::isfinite(raw)) { return false; }
    term = filter.calc(raw, dt);
    return std::isfinite(term);
}

}  // namespace ctl::pid
