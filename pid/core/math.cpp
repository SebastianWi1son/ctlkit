#include "pid/pid.hpp"
#include "common/numeric_predicates.hpp"

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#  error "PID numerical guards require finite-math assumptions to be disabled"
#endif

namespace ctl::pid {

float PID::fabs(float val) {
    return (val > 0.0f) ? val : -val;
}

float PID::constrainf(float val, const LimitRange &range) {
    if (!range.enabled_) { return val; }
    if (val > range.upper_) { return range.upper_; }
    if (val < range.lower_) { return range.lower_; }
    return val;
}

bool PID::is_finite(float x) {
    return common::is_finite(x);
}

}  // namespace ctl::pid
