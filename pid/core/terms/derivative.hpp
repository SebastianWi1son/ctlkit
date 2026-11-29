#pragma once

#include "pid/core/contracts/step.hpp"
#include "pid/core/kernel.hpp"
// Not for std::isfinite here: the propagation argument below needs IEEE NaN/inf, which this header enforces.
#include "common/numeric_predicates.hpp"

namespace ctl::pid::detail {

// Derivative-on-measurement through the first-order filter whose state is the derivative history.
// The result is not checked here: a non-finite difference, factor or product stays non-finite in
// the filter output (alpha > 0, or alpha == 0 and 0 * inf is NaN) and in every later sum, and
// detail::step checks those sums before any clamp, comparison or selection could hide it.
// With kd == 0 the measurement difference is still formed, so its overflow still fails the step.
[[nodiscard]] inline float calc_derivative(const Config &configuration, const Coefficients &coefficients,
                                           const History &previous, const StepInput &input) {
    const float raw_derivative = input.has_meas_dot_
        ? -configuration.gains_.kd_ * input.meas_dot_
        : coefficients.derivative_ * (input.measure_ - previous.measure_previous_);
    // Same operands and order as signal::lpf::LPF::calc with the history as its state.
    return coefficients.filter_alpha_ * raw_derivative + coefficients.filter_keep_ * previous.output_derivative_;
}

}
