#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Trapezoid residual requires strict floating-point arithmetic"
#endif

// Internal binary32 mechanisms only: no Phase, constraints, Solver or state.
// Requires ties-to-even, gradual underflow and float-precision operations.
namespace ctl::planning::trapezoid::detail::numerics {

// 1. Canonical phase arithmetic: construction and queries round identically.
[[nodiscard]] inline float span(float initial_rate, float accel, float elapsed) {
    const volatile float span_rate = initial_rate * elapsed;
    const volatile float rate_half_change = 0.5f * accel * elapsed;
    const volatile float span_accel = rate_half_change * elapsed;
    return span_rate + span_accel;
}

[[nodiscard]] inline float rate_at(float initial_rate, float accel, float elapsed) {
    const volatile float rate_change = accel * elapsed;
    return initial_rate + rate_change;
}

// 2. Fixed-size exact residual expansion; unrepresentable arithmetic fails.
namespace residual {

constexpr unsigned int residual_capacity = 6;

inline float numerical_nan() {
    return std::numeric_limits<float>::quiet_NaN();
}

// Exponent of the least significant nonzero bit of a finite nonzero float.
// Keep the expansion helpers out of line on GCC/Clang, as before extraction.
// The attribute controls code size; correctness does not depend on it.
[[gnu::noinline]] inline int least_bit_exponent(float value) {
    int exponent = 0;
    const float fraction = std::frexp(std::fabs(value), &exponent);
    auto significand = static_cast<unsigned int>(std::ldexp(fraction, 24));
    int trailing = 0;
    while ((significand & 1U) == 0U) {
        significand >>= 1U;
        ++trailing;
    }
    return exponent - 24 + trailing;
}

// Fixed-size, zero-eliminating TwoSum expansion (no allocation).
// Reference: Shewchuk, Adaptive Precision Floating-Point Arithmetic, grow-expansion.
[[gnu::noinline]] inline bool add_residual_term(float (&terms)[residual_capacity], unsigned int &count,
                                               float value) {
    if (value == 0.0f) { return true; }
    float next[residual_capacity]{};
    unsigned int next_count = 0;
    float sum = value;
    for (unsigned int i = 0; i < count; ++i) {
        const float sum_hi = sum + terms[i];
        const float term_virtual = sum_hi - sum;
        const float sum_virtual = sum_hi - term_virtual;
        const float sum_lo = (sum - sum_virtual) + (terms[i] - term_virtual);
        if (!std::isfinite(sum_hi) || !std::isfinite(term_virtual)
            || !std::isfinite(sum_virtual) || !std::isfinite(sum_lo)) { return false; }
        if (sum_lo != 0.0f) {
            if (next_count == residual_capacity) { return false; }
            next[next_count++] = sum_lo;
        }
        sum = sum_hi;
    }
    if (sum != 0.0f) {
        if (next_count == residual_capacity) { return false; }
        next[next_count++] = sum;
    }
    count = next_count;
    for (unsigned int i = 0; i < count; ++i) { terms[i] = next[i]; }
    return true;
}

[[gnu::noinline]] inline bool add_residual_product(float (&terms)[residual_capacity], unsigned int &count,
                                                  float first, float second) {
    if (first == 0.0f || second == 0.0f) { return true; }
    // Every exact product bit must fit binary32's minimum quantum, 2^-149.
    // Otherwise FMA's product tail can itself underflow and lose the sign.
    if (least_bit_exponent(first) + least_bit_exponent(second) < -149) { return false; }
    const float product_hi = first * second;
    const float product_lo = std::fma(first, second, -product_hi);
    if (!std::isfinite(product_hi) || !std::isfinite(product_lo)) { return false; }
    return add_residual_term(terms, count, product_hi)
        && add_residual_term(terms, count, product_lo);
}

} // namespace residual

// 3. Bounded representable selection; the caller defines the safe prefix.
// Nonnegative IEEE binary32 bit patterns have the same order as their values.
// The inclusive search range has fewer than 2^31 elements: at most 31 halvings.
// accepts must be true on a prefix of [0, upper] and false afterwards.
template <typename Predicate>
bool select_bounded_duration(float upper, Predicate accepts, float &selected) {
    static_assert(sizeof(float) == sizeof(std::uint32_t));
    static_assert(std::numeric_limits<float>::is_iec559
        && std::numeric_limits<float>::digits == 24
        && std::numeric_limits<float>::max_exponent == 128);
    if (!std::isfinite(upper) || upper < 0.0f) { return false; }
    if (accepts(upper)) {
        selected = upper;
        return true;
    }
    if (!accepts(0.0f)) { return false; }

    std::uint32_t lower_bits = 0;
    std::uint32_t upper_bits = 0;
    const float upper_nonnegative = upper == 0.0f ? 0.0f : upper;
    std::memcpy(&upper_bits, &upper_nonnegative, sizeof(upper_bits));
    for (unsigned int step = 0; step < 31 && lower_bits < upper_bits; ++step) {
        const std::uint32_t middle_bits = lower_bits + (upper_bits - lower_bits + 1U) / 2U;
        float middle = 0.0f;
        std::memcpy(&middle, &middle_bits, sizeof(middle));
        if (accepts(middle)) {
            lower_bits = middle_bits;
        } else {
            upper_bits = middle_bits - 1U;
        }
    }
    if (lower_bits != upper_bits) { return false; }
    std::memcpy(&selected, &lower_bits, sizeof(selected));
    return true;
}

} // namespace ctl::planning::trapezoid::detail::numerics

namespace ctl::planning::trapezoid::detail {

// 4. Trapezoid stop residual: a * (target - start) - rate * abs(rate) / 2.
[[nodiscard]] inline float calculate_stop_residual(float value_start, float value_target,
                                                  float rate_initial, float accel_max) {
    static_assert(std::numeric_limits<float>::is_iec559
        && std::numeric_limits<float>::digits == 24
        && std::numeric_limits<float>::min_exponent == -125,
        "Trapezoid residual requires IEEE binary32");
    if (!std::isfinite(value_start) || !std::isfinite(value_target)
        || !std::isfinite(rate_initial) || !std::isfinite(accel_max)
        || accel_max <= 0.0f) { return numerics::residual::numerical_nan(); }

    const float span_hi = value_target - value_start;
    const float start_virtual = value_target - span_hi;
    const float target_virtual = span_hi + start_virtual;
    const float span_lo = (value_target - target_virtual) + (start_virtual - value_start);
    if (!std::isfinite(span_hi) || !std::isfinite(start_virtual)
        || !std::isfinite(target_virtual) || !std::isfinite(span_lo)) { return numerics::residual::numerical_nan(); }

    const float half_rate = 0.5f * rate_initial;
    if (rate_initial != 0.0f && half_rate == 0.0f) { return numerics::residual::numerical_nan(); }
    float terms[numerics::residual::residual_capacity]{};
    unsigned int count = 0;
    if (!numerics::residual::add_residual_product(terms, count, accel_max, span_hi)
        || !numerics::residual::add_residual_product(terms, count, accel_max, span_lo)
        || !numerics::residual::add_residual_product(terms, count, -half_rate, std::fabs(rate_initial))) { return numerics::residual::numerical_nan(); }
    float residual_stop = 0.0f;
    for (unsigned int i = 0; i < count; ++i) { residual_stop += terms[i]; }
    if (!std::isfinite(residual_stop) || (count != 0 && residual_stop == 0.0f)) { return numerics::residual::numerical_nan(); }
    return residual_stop;
}

} // namespace ctl::planning::trapezoid::detail
