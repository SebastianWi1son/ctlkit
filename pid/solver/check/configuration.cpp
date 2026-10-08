#include "pid/pid.hpp"

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#  error "PID numerical guards require finite-math assumptions to be disabled"
#endif

namespace ctl::pid {

bool PID::gains_valid(const Gains &g) {
    return is_finite(g.kp_) && is_finite(g.ki_) && is_finite(g.kd_);
}

bool PID::config_valid() const {
    const Limits &l = cfg_.limits_;
    const Tunings &t = cfg_.tunings_;
    return gains_valid(cfg_.gains_)
        && range_valid(l.out_range_) && range_valid(l.i_range_)
        && is_finite(t.thresh_i_sep_) && is_finite(t.max_rate_out_)
        && is_finite(t.d_filter_Tf_) && t.d_filter_Tf_ >= 0.0f;
}

bool PID::range_valid(const LimitRange &range) {
    if (!is_finite(range.lower_) || !is_finite(range.upper_)) { return false; }
    // Zero must remain a valid construction/reset state.
    return !range.enabled_ || (range.lower_ <= 0.0f && range.upper_ >= 0.0f);
}

}  // namespace ctl::pid
