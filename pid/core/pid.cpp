#include "pid/core/pid.hpp"
#include "pid/core/kernel.hpp"
#include "common/numeric_predicates.hpp"
#include "pid/core/math/limits.hpp"
#include "pid/core/terms/derivative.hpp"
#include "pid/core/terms/integral.hpp"

#include <cmath>

namespace ctl::pid {
namespace {

bool calc_output(const Config &configuration, float output_requested, float &output,
                 bool &saturated, Diagnostics *diagnostics) {
    // Validate before clamping: saturation must not hide overflow. On the normal path this is also
    // the check for a non-finite derivative or P+D+FF sum (see detail::step).
    if (!std::isfinite(output_requested)) { return false; }
    output = detail::clamp_value(output_requested, configuration.limits_.out_range_);
    saturated = output != output_requested;
    if (diagnostics != nullptr) {
        diagnostics->output_requested_ = output_requested;
        diagnostics->output_limited_ = output;
    }
    return true;
}

}  // namespace

void detail::prepare(Coefficients &coefficients, const Config &configuration, float dt) {
    const auto &gains = configuration.gains_;
    const auto &tunings = configuration.tunings_;
    coefficients.dt_ = dt;
    coefficients.integral_ = gains.ki_ * dt * 0.5f;
    coefficients.derivative_ = -gains.kd_ * (1.0f / dt);
    coefficients.filter_alpha_ = dt / (tunings.d_filter_Tf_ + dt);
    coefficients.filter_keep_ = 1.0f - coefficients.filter_alpha_;
    // Only the back-calculation path reads this factor, and only when Tt > 0.
    coefficients.back_calculation_ = tunings.back_calculation_Tt_ > 0.0f
        ? dt / (tunings.back_calculation_Tt_ + dt) : 0.0f;
}

CoreError detail::step(const Config &configuration, const Coefficients &coefficients,
                       const History &previous, const StepInput &input,
                       History &history_next, State &observation, StepStatus &status,
                       Diagnostics *diagnostics) {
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
    const float term_derivative = detail::calc_derivative(configuration, coefficients, previous, input);
    float non_integral = term_proportional + term_derivative;
    if (input.feedforward_ != 0.0f) { non_integral += input.feedforward_; }

    detail::IntegralResult integral;
    float output;
    float integral_next;
    bool out_saturated = false;
    if (input.tracking_) {
        const auto error_tracking = detail::calc_tracking_integral(configuration, input, non_integral, integral.value_);
        if (error_tracking != CoreError::none) { return error_tracking; }
        output = input.tracking_output_;
        integral_next = integral.value_;
        integral.is_frozen_ = previous.integral_frozen_;
        if (diagnostics != nullptr) { diagnostics->integral_feedback_ = 0.0f; }
    } else {
        if (!detail::calc_integral(configuration, coefficients, previous, input, error, non_integral, integral)) {
            return CoreError::numerical_failure;
        }
        const float output_requested = non_integral + integral.value_;
        if (!calc_output(configuration, output_requested, output, out_saturated, diagnostics)) {
            return CoreError::numerical_failure;
        }
        if (!detail::calc_integral_feedback(configuration, coefficients, output_requested,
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
    status.i_frozen_ = !input.tracking_ && integral.is_frozen_;
    status.tracking_ = input.tracking_;
    status.i_saturated_ = integral.is_saturated_;
    status.i_blocked_ = integral.is_blocked_;
    if (diagnostics != nullptr) {
        diagnostics->dt_used_ = input.dt_;
        diagnostics->integral_next_ = integral_next;
    }
    return CoreError::none;
}

Candidate Core::calc(const Config &configuration, const History &previous, const StepInput &input) {
    // No persistent state: the dt-dependent factors are computed for this call only.
    detail::Coefficients coefficients;
    detail::prepare(coefficients, configuration, input.dt_);
    Candidate candidate;
    candidate.error_ = detail::step(configuration, coefficients, previous, input, candidate.history_,
                                    candidate.observation_, candidate.status_, nullptr);
    return candidate;
}

Candidate Core::calc_with_diagnostics(const Config &configuration, const History &previous,
                                      const StepInput &input, Diagnostics &diagnostics) {
    diagnostics = {};
    detail::Coefficients coefficients;
    detail::prepare(coefficients, configuration, input.dt_);
    Candidate candidate;
    candidate.error_ = detail::step(configuration, coefficients, previous, input, candidate.history_,
                                    candidate.observation_, candidate.status_, &diagnostics);
    // A failed step may have written some fields; deliver the empty value instead.
    if (candidate.error_ != CoreError::none) { diagnostics = {}; }
    return candidate;
}

}
