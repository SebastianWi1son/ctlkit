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
    // Validate before clamping: saturation must not hide overflow.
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

CoreError detail::step(const Config &configuration, const History &previous,
                       const StepInput &input, History &history_next, State &observation,
                       StepStatus &status, Diagnostics *diagnostics) {
    const auto &gains = configuration.gains_;

    const float error = input.command_ - input.measure_;
    const float term_proportional = gains.kp_ * error;
    if (!std::isfinite(error) || !std::isfinite(term_proportional)) { return CoreError::numerical_failure; }

    float term_derivative;
    if (!detail::calc_derivative(configuration, previous, input, term_derivative)) { return CoreError::numerical_failure; }
    const float term_pd = term_proportional + term_derivative;
    if (!std::isfinite(term_pd)) { return CoreError::numerical_failure; }

    float non_integral = term_pd;
    if (input.feedforward_ != 0.0f) {
        non_integral += input.feedforward_;
        if (!std::isfinite(non_integral)) { return CoreError::numerical_failure; }
    }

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
        if (!detail::calc_integral(configuration, previous, input, error, non_integral, integral)) {
            return CoreError::numerical_failure;
        }
        const float output_requested = non_integral + integral.value_;
        if (!calc_output(configuration, output_requested, output, out_saturated, diagnostics)) {
            return CoreError::numerical_failure;
        }
        if (!detail::calc_integral_feedback(configuration, input, output_requested,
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
    Candidate candidate;
    candidate.error_ = detail::step(configuration, previous, input, candidate.history_,
                                    candidate.observation_, candidate.status_, nullptr);
    return candidate;
}

Candidate Core::calc_with_diagnostics(const Config &configuration, const History &previous,
                                      const StepInput &input, Diagnostics &diagnostics) {
    diagnostics = {};
    Candidate candidate;
    candidate.error_ = detail::step(configuration, previous, input, candidate.history_,
                                    candidate.observation_, candidate.status_, &diagnostics);
    // A failed step may have written some fields; deliver the empty value instead.
    if (candidate.error_ != CoreError::none) { diagnostics = {}; }
    return candidate;
}

}
