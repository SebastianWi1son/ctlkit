#pragma once

// CTL_FORCE_INLINE: for tiny helpers on per-tick paths that size-optimising builds would
// otherwise call out of line (measured for PID at -Os, docs/shared/research/pid_target_cost.md).
// Not for whole algorithms: forcing a large body inline multiplies code size.
#if defined(__GNUC__) || defined(__clang__)
#define CTL_FORCE_INLINE __attribute__((always_inline)) inline
#elif defined(_MSC_VER)
#define CTL_FORCE_INLINE __forceinline
#else
#define CTL_FORCE_INLINE inline
#endif

// CTL_NOINLINE: keeps rarely run work (a coefficient refresh on a dt or configuration change) out of
// the per-tick body, so its divisions stay off the steady path and the static profile can show it.
#if defined(__GNUC__) || defined(__clang__)
#define CTL_NOINLINE __attribute__((noinline))
#elif defined(_MSC_VER)
#define CTL_NOINLINE __declspec(noinline)
#else
#define CTL_NOINLINE
#endif
