#include "profile_construction.hpp"
#include "planning/trapezoid/core/evaluate/phase_reference.hpp"
#include "planning/trapezoid/core/math/math.hpp"

#include <cmath>
#include <limits>

#if defined(__FAST_MATH__) \
    || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Trapezoid residual requires strict floating-point arithmetic"
#endif

namespace ctl::planning::trapezoid::detail {

namespace {

constexpr unsigned int residual_capacity = 6;

float numerical_nan() {
    return std::numeric_limits<float>::quiet_NaN();
}

// Exponent of the least significant nonzero bit of a finite nonzero float.
int least_bit_exponent(float value) {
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
bool add_residual_term(float (&terms)[residual_capacity], unsigned int &count,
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
            || !std::isfinite(sum_virtual) || !std::isfinite(sum_lo)) {
            return false;
        }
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

bool add_residual_product(float (&terms)[residual_capacity], unsigned int &count,
                          float first, float second) {
    if (first == 0.0f || second == 0.0f) { return true; }
    // Every exact product bit must fit binary32's minimum quantum, 2^-149.
    // Otherwise FMA's product tail can itself underflow and lose the sign.
    if (least_bit_exponent(first) + least_bit_exponent(second) < -149) {
        return false;
    }
    const float product_hi = first * second;
    const float product_lo = std::fma(first, second, -product_hi);
    if (!std::isfinite(product_hi) || !std::isfinite(product_lo)) { return false; }
    return add_residual_term(terms, count, product_hi)
        && add_residual_term(terms, count, product_lo);
}

PlanSolution invalid_plan() {
    const float invalid = numerical_nan();
    return {invalid, {invalid, invalid, invalid}, false};
}

} // namespace

float calculate_stop_residual(float value_start, float value_target,
                             float rate_initial, float accel_max) {
    static_assert(std::numeric_limits<float>::is_iec559
        && std::numeric_limits<float>::digits == 24
        && std::numeric_limits<float>::min_exponent == -125,
        "Trapezoid residual requires IEEE binary32");
    if (!std::isfinite(value_start) || !std::isfinite(value_target)
        || !std::isfinite(rate_initial) || !std::isfinite(accel_max)
        || accel_max <= 0.0f) { return numerical_nan(); }

    const float span_hi = value_target - value_start;
    const float start_virtual = value_target - span_hi;
    const float target_virtual = span_hi + start_virtual;
    const float span_lo = (value_target - target_virtual) + (start_virtual - value_start);
    if (!std::isfinite(span_hi) || !std::isfinite(start_virtual)
        || !std::isfinite(target_virtual) || !std::isfinite(span_lo)) {
        return numerical_nan();
    }

    const float half_rate = 0.5f * rate_initial;
    if (rate_initial != 0.0f && half_rate == 0.0f) { return numerical_nan(); }
    float terms[residual_capacity]{};
    unsigned int count = 0;
    if (!add_residual_product(terms, count, accel_max, span_hi)
        || !add_residual_product(terms, count, accel_max, span_lo)
        || !add_residual_product(terms, count, -half_rate, std::fabs(rate_initial))) {
        return numerical_nan();
    }
    float residual_stop = 0.0f;
    for (unsigned int i = 0; i < count; ++i) { residual_stop += terms[i]; }
    if (!std::isfinite(residual_stop) || (count != 0 && residual_stop == 0.0f)) {
        return numerical_nan();
    }
    return residual_stop;
}

PlanSolution calculate_plan(float value_start, float value_target,
                            float rate_initial, const RateTrapezoidConstrains &constraints) {
    if (value_start == value_target && rate_initial == 0.0f) {
        return {1.0f, {0.0f, 0.0f, 0.0f}, true};
    }
    const float accel_max = constraints.max_accel_;
    const float rate_max = constraints.max_rate_;
    if (!std::isfinite(rate_max) || rate_max <= 0.0f
        || !std::isfinite(rate_initial) || std::fabs(rate_initial) > rate_max) {
        return invalid_plan();
    }
    const float residual_stop = calculate_stop_residual(value_start, value_target,
        rate_initial, accel_max);
    if (!std::isfinite(residual_stop)) { return invalid_plan(); }
    const float direction = residual_stop >= 0.0f ? 1.0f : -1.0f;
    const float rate_directed = rate_initial * direction;
    const float residual_abs = std::fabs(residual_stop);
    const float rate_peak_square = rate_directed >= 0.0f
        ? std::fma(rate_directed, rate_directed, residual_abs) : residual_abs;
    const float rate_max_square = rate_max * rate_max;
    if (!std::isfinite(rate_peak_square) || rate_peak_square < 0.0f
        || (residual_abs != 0.0f && rate_peak_square == 0.0f)
        || !std::isfinite(rate_max_square) || rate_max_square <= 0.0f) {
        return invalid_plan();
    }

    float duration_accel = 0.0f;
    float duration_cruise = 0.0f;
    float rate_peak = rate_max;
    if (rate_peak_square >= rate_max_square) {
        duration_accel = (rate_max - rate_directed) / accel_max;
        const float cruise_square = rate_peak_square - rate_max_square;
        duration_cruise = (cruise_square / rate_max) / accel_max;
        if (cruise_square != 0.0f && duration_cruise == 0.0f) { return invalid_plan(); }
    } else {
        rate_peak = std::sqrt(rate_peak_square);
        if (rate_directed >= 0.0f) {
            const float denominator = rate_peak + rate_directed;
            if (!std::isfinite(denominator) || denominator <= 0.0f) { return invalid_plan(); }
            duration_accel = (residual_abs / denominator) / accel_max;
            if (residual_abs != 0.0f && duration_accel == 0.0f) { return invalid_plan(); }
        } else {
            duration_accel = (rate_peak - rate_directed) / accel_max;
        }
    }
    const float duration_brake = rate_peak / accel_max;
    const float duration_total = duration_accel + duration_cruise + duration_brake;
    if (!std::isfinite(duration_accel) || duration_accel < 0.0f
        || !std::isfinite(duration_cruise) || duration_cruise < 0.0f
        || !std::isfinite(duration_brake) || duration_brake < 0.0f
        || (rate_peak != 0.0f && duration_brake == 0.0f)
        || !std::isfinite(duration_total) || duration_total <= 0.0f) {
        return invalid_plan();
    }
    return {direction, {duration_accel, duration_cruise, duration_brake}, true};
}

namespace {

Phase construct_next_phase(const Phase &previous, float next_accel, float duration) {
    auto phase_start = previous.duration_ == 0.0f ? previous.phase_start_
        : evaluate_phase_reference(previous, previous.duration_);
    phase_start.accel_ = next_accel;
    return {phase_start, duration};
}

} // namespace

// Assemble the profile from its first reference and phase timing.
RateTrapezoidProfile construct_profile(float target,
                                       const ReferenceState &first_phase_start,
                                       const PhaseTiming &timing) {
    RateTrapezoidProfile profile;
    profile.target_ = target;
    profile.phase_[0] = {first_phase_start, timing.accel_time_};
    profile.phase_[1] = construct_next_phase(profile.phase_[0], 0.0f, timing.cruise_time_);
    profile.phase_[2] = construct_next_phase(profile.phase_[1], -first_phase_start.accel_, timing.brake_time_);
    profile.duration_ = timing.accel_time_ + timing.cruise_time_ + timing.brake_time_;
    return profile;
}


} // namespace ctl::planning::trapezoid::detail
