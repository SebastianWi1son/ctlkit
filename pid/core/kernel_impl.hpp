#pragma once

// Definitions of the kernel templates declared in core/kernel.hpp. Internal: only the library's own
// translation units include this header, so every instance is compiled with the library's options.
#include "pid/core/kernel.hpp"
#include "common/force_inline.hpp"
#include "common/numeric_predicates.hpp"
#include "pid/core/math/limits.hpp"
#include "pid/core/terms/derivative.hpp"
#include "pid/core/terms/integral.hpp"

#include <cmath>

// A disabled term still takes part in its addition as +0.0f, which keeps signed zeros identical to the
// full feature set; -fno-signed-zeros would fold those additions away.
#if defined(__NO_SIGNED_ZEROS__)
#error "ctlkit PID kernel requires signed zeros"
#endif

namespace ctl::pid::detail {

template <class Features>
CTL_NOINLINE Coefficients prepare(const Config &configuration, float dt) {
    static_assert(FeatureRules<Features>::valid);
    Coefficients coefficients;
    const auto &gains = configuration.gains_;
    const auto &tunings = configuration.tunings_;
    coefficients.dt_ = dt;
    if constexpr (Features::integral) { coefficients.integral_ = gains.ki_ * dt * 0.5f; }
    if constexpr (Features::derivative) {
        coefficients.derivative_ = -gains.kd_ * (1.0f / dt);
        coefficients.filter_alpha_ = dt / (tunings.d_filter_Tf_ + dt);
        coefficients.filter_keep_ = 1.0f - coefficients.filter_alpha_;
    }
    // Only the back-calculation path reads this factor, and only when Tt > 0.
    if constexpr (Features::back_calculation) {
        coefficients.back_calculation_ = tunings.back_calculation_Tt_ > 0.0f
            ? dt / (tunings.back_calculation_Tt_ + dt) : 0.0f;
    }
    return coefficients;
}

template <class Features>
inline bool calc_output(const Config &configuration, float output_requested, float &output,
                        bool &saturated, Diagnostics *diagnostics) {
    // Validate before clamping: saturation must not hide overflow. On the normal path this is also
    // the check for a non-finite derivative or P+D+FF sum (see detail::step).
    if (!std::isfinite(output_requested)) { return false; }
    output = clamp_if<Features::output_limit>(output_requested, configuration.limits_.out_range_);
    if constexpr (Features::output_limit) {
        saturated = output != output_requested;
    } else {
        saturated = false;
    }
    if (diagnostics != nullptr) {
        diagnostics->output_requested_ = output_requested;
        diagnostics->output_limited_ = output;
    }
    return true;
}

template <class Features>
CoreError step(const Config &configuration, const Coefficients &coefficients,
               const History &previous, const StepInput &input,
               History &history_next, State &observation, StepStatus &status,
               Diagnostics *diagnostics) {
    static_assert(FeatureRules<Features>::valid);
    const auto &gains = configuration.gains_;

    // No term is checked where it is formed. Inputs and history are finite, so a non-finite value
    // here comes from an overflow (or 0 * inf) and stays non-finite through every later sum:
    //  - error reaches the integral request (error sum, checked before the separation threshold
    //    comparison, the clamp and the integral selection); on the tracking path it reaches the
    //    balance through P, because kp * error is non-finite too (kp finite, 0 * inf is NaN);
    //  - P, D and feedforward reach the tracking balance, the conditional baseline and the output
    //    request, each checked before any clamp, comparison or selection could hide them.
    // A step succeeds only when those checks pass, which makes every committed value finite.
    const float error = input.command_ - input.measure_;
    const float term_proportional = gains.kp_ * error;
    // A disabled derivative is +0.0f and still takes part in the sum below, so signed zeros match the
    // full feature set with kd == 0 and an unseeded derivative history.
    float term_derivative = 0.0f;
    if constexpr (Features::derivative) {
        term_derivative = detail::calc_derivative(configuration, coefficients, previous, input);
    }
    float non_integral = term_proportional + term_derivative;
    if constexpr (Features::feedforward) {
        if (input.feedforward_ != 0.0f) { non_integral += input.feedforward_; }
    }

    detail::IntegralResult integral;
    float output = 0.0f;
    float integral_next = 0.0f;
    bool out_saturated = false;
    bool tracking = false;
    if constexpr (Features::integral) { tracking = input.tracking_; }
    if (tracking) {
        if constexpr (Features::integral) {
            const auto error_tracking = detail::calc_tracking_integral<Features>(configuration, input, non_integral,
                                                                                integral.value_);
            if (error_tracking != CoreError::none) { return error_tracking; }
            output = input.tracking_output_;
            integral_next = integral.value_;
            integral.is_frozen_ = previous.integral_frozen_;
            if (diagnostics != nullptr) { diagnostics->integral_feedback_ = 0.0f; }
        }
    } else {
        // A disabled integral stays +0.0f and is still added, like the disabled derivative above.
        if constexpr (Features::integral) {
            if (!detail::calc_integral<Features>(configuration, coefficients, previous, input, error, non_integral,
                                                 integral)) {
                return CoreError::numerical_failure;
            }
        }
        const float output_requested = non_integral + integral.value_;
        if (!calc_output<Features>(configuration, output_requested, output, out_saturated, diagnostics)) {
            return CoreError::numerical_failure;
        }
        if (!detail::calc_integral_feedback<Features>(configuration, coefficients, output_requested,
                                                     output, integral.value_, integral_next, diagnostics)) {
            return CoreError::numerical_failure;
        }
    }

    // Every check has passed and previous is no longer read: history_next may alias it.
    history_next = {integral_next, error, input.measure_, term_derivative, output, integral.is_frozen_};
    observation = {
        error, term_proportional, term_derivative, integral.value_, output, input.feedforward_
    };
    status.out_saturated_ = out_saturated;
    status.i_frozen_ = !tracking && integral.is_frozen_;
    status.tracking_ = tracking;
    status.i_saturated_ = integral.is_saturated_;
    status.i_blocked_ = integral.is_blocked_;
    if (diagnostics != nullptr) {
        diagnostics->dt_used_ = input.dt_;
        diagnostics->integral_next_ = integral_next;
    }
    return CoreError::none;
}

// FullFeatures is instantiated once, in core/pid.cpp; the solver links to that copy instead of
// compiling a second one.
extern template Coefficients prepare<FullFeatures>(const Config &configuration, float dt);
extern template CoreError step<FullFeatures>(const Config &configuration, const Coefficients &coefficients,
                                             const History &previous, const StepInput &input,
                                             History &history_next, State &observation, StepStatus &status,
                                             Diagnostics *diagnostics);

}
