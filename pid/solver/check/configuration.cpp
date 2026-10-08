#include <cmath>
#include "pid/pid.hpp"

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#  error "PID numerical guards require finite-math assumptions to be disabled"
#endif

namespace ctl::pid {

bool PID::gains_valid(const Gains &g) {
    return std::isfinite(g.kp_) && std::isfinite(g.ki_) && std::isfinite(g.kd_);
}

bool PID::config_valid() const {
    const Limits &l = cfg_.limits_;
    const Tunings &t = cfg_.tunings_;
    return gains_valid(cfg_.gains_)
        && range_valid(l.out_range_) && range_valid(l.i_range_)
        && std::isfinite(t.thresh_i_sep_) && std::isfinite(t.max_rate_out_)
        && std::isfinite(t.d_filter_Tf_) && t.d_filter_Tf_ >= 0.0f;
}

bool PID::range_valid(const LimitRange &range) {
    if (!std::isfinite(range.lower_) || !std::isfinite(range.upper_)) { return false; }
    // Zero must remain a valid construction/reset state.
    return !range.enabled_ || (range.lower_ <= 0.0f && range.upper_ >= 0.0f);
}

}  // namespace ctl::pid
