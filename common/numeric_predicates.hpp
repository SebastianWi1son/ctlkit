#pragma once

#include <cmath>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "ctlkit predicates require finite-value checks"
#endif

namespace ctl::shared {

// A numeric property only; the consuming component assigns the error category.
[[nodiscard]] inline bool is_finite(float value) {
    return std::isfinite(value);
}

} // namespace ctl::shared

namespace ctl::common {

// Match the directory name while preserving the existing function identity.
using ctl::shared::is_finite;

} // namespace ctl::common
