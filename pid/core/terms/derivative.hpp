#pragma once

#include "pid/core/contracts/step.hpp"
#include "common/numeric_predicates.hpp"
#include "signal/lpf/core/lpf.hpp"

#include <cmath>

namespace ctl::pid::detail {

inline bool calc_derivative(const Config &configuration, const History &previous,
                            const StepInput &input, float &term_derivative) {
    const auto &gains = configuration.gains_;
    const auto &tunings = configuration.tunings_;

    float raw_derivative;
    if (input.has_meas_dot_) {
        raw_derivative = -gains.kd_ * input.meas_dot_;
    } else {
        const float difference = input.measure_ - previous.measure_previous_;
        const float factor = -gains.kd_ * (1.0f / input.dt_);
        if (!std::isfinite(difference) || !std::isfinite(factor)) { return false; }
        raw_derivative = factor * difference;
    }
    if (!std::isfinite(raw_derivative)) { return false; }

    signal::lpf::LPF filter(tunings.d_filter_Tf_);
    filter.set_state(previous.output_derivative_);
    term_derivative = filter.calc(raw_derivative, input.dt_);
    return std::isfinite(term_derivative);
}

}
