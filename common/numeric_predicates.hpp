#pragma once

#include <cmath>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "ctlkit predicates require finite-value checks"
#endif

// Use std::isfinite directly; this header enforces the required math mode.
