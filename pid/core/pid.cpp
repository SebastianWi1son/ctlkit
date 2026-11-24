#include "pid/core/pid.hpp"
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

Candidate calc_step(const Config &configuration, const History &previous,
                    const StepInput &input, Diagnostics *diagnostics) {
    const auto &gains = configuration.gains_;
    Candidate candidate;

    const float error = input.command_ - input.measure_;
    const float term_proportional = gains.kp_ * error;
    if (!std::isfinite(error) || !std::isfinite(term_proportional)) { return candidate; }

    float term_derivative;
    if (!detail::calc_derivative(configuration, previous, input, term_derivative)) { return candidate; }
    const float term_pd = term_proportional + term_derivative;
    if (!std::isfinite(term_pd)) { return candidate; }

    float non_integral = term_pd;
    if (input.feedforward_ != 0.0f) {
        non_integral += input.feedforward_;
        if (!std::isfinite(non_integral)) { return candidate; }
    }

    detail::IntegralResult integral;
    float output;
    float integral_next;
    if (input.tracking_) {
        const auto error_tracking = detail::calc_tracking_integral(configuration, input, non_integral, integral.value_);
        if (error_tracking != CoreError::none) { candidate.error_ = error_tracking; return candidate; }
        output = input.tracking_output_;
        integral_next = integral.value_;
        integral.is_frozen_ = previous.integral_frozen_;
        if (diagnostics != nullptr) { diagnostics->integral_feedback_ = 0.0f; }
    } else {
        if (!detail::calc_integral(configuration, previous, input, error, non_integral, integral)) { return candidate; }
        const float output_requested = non_integral + integral.value_;
        if (!calc_output(configuration, output_requested, output,
                         candidate.status_.out_saturated_, diagnostics)) { return candidate; }
        if (!detail::calc_integral_feedback(configuration, input, output_requested,
                                           output, integral.value_, integral_next, diagnostics)) { return candidate; }
    }
    candidate.history_ = {integral_next, error, input.measure_, term_derivative, output, integral.is_frozen_};
    candidate.observation_ = {
        error, term_proportional, term_derivative, integral.value_, output, input.feedforward_
    };
    candidate.status_.i_frozen_ = !input.tracking_ && integral.is_frozen_;
    candidate.status_.tracking_ = input.tracking_;
    candidate.status_.i_saturated_ = integral.is_saturated_;
    candidate.status_.i_blocked_ = integral.is_blocked_;
    candidate.error_ = CoreError::none;
    if (diagnostics != nullptr) {
        diagnostics->dt_used_ = input.dt_;
        diagnostics->integral_next_ = integral_next;
    }
    return candidate;
}

}  // namespace

Candidate Core::calc(const Config &configuration, const History &previous, const StepInput &input) {
    return calc_step(configuration, previous, input, nullptr);
}

Candidate Core::calc_with_diagnostics(const Config &configuration, const History &previous,
                                      const StepInput &input, Diagnostics &diagnostics) {
    diagnostics = {};
    Diagnostics pending;
    const auto candidate = calc_step(configuration, previous, input, &pending);
    if (candidate.error_ == CoreError::none) { diagnostics = pending; }
    return candidate;
}

}
