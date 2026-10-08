#include <cmath>
#include "pid/pid.hpp"

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#  error "PID numerical guards require finite-math assumptions to be disabled"
#endif

namespace ctl::pid {

PID::PID(const Config &cfg)
    : cfg_(cfg),
      integral_(0.0f), error_prev_(0.0f), measure_prev_(0.0f), last_output_(0.0f),
      d_filter_(cfg.tunings_.d_filter_Tf_),
      ramp_out_(cfg.tunings_.max_rate_out_) {
    input_fault_ = !config_valid();
}

float PID::calc(float cmd, float measure, float dt, const Ports *ports) {
    // Reject invalid configuration and inputs before touching control history.
    if (!config_valid() || !std::isfinite(cmd) || !std::isfinite(measure) || !std::isfinite(dt)) { return reject_tick(); }

    // External ports injection
    const float *meas_dot = (ports != nullptr) ? ports->meas_dot_ : nullptr;
    if (meas_dot != nullptr && !std::isfinite(*meas_dot)) { return reject_tick(); }

    const float ff_term = (ports != nullptr) ? ports->feedforward_ : 0.0f;
    if (!std::isfinite(ff_term)) { return reject_tick(); }

    // dt gating
    Status next_status;
    next_status.dt_rejected_ = (dt < 1e-9f || dt > 0.5f);
    if (next_status.dt_rejected_) { dt = 0.001f; }

    // Advance local candidates; a rejected tick leaves all history untouched.
    signal::lpf::LPF next_filter = d_filter_;
    signal::ramp::Ramp next_ramp = ramp_out_;
    // --- p_term & d_term ---
    const float error = cmd - measure;
    const float p_term = cfg_.gains_.kp_ * error;
    float d_term;
    if (!std::isfinite(error) || !std::isfinite(p_term)
        || !calc_derivative(measure, dt, meas_dot, next_filter, d_term)) { return reject_tick(); }
    // --- pd term ---
    const float pd_term = p_term + d_term;
    if (!std::isfinite(pd_term)) { return reject_tick(); }
    // Preserve the original arithmetic when feedforward is zero.

    // --- non_integral (ff_term included) ---
    float non_integral = pd_term;
    if (ff_term != 0.0f) {
        non_integral += ff_term;
        if (!std::isfinite(non_integral)) { return reject_tick(); }
    }

    IntegralResult i{};
    if (!calc_integral_candidate(error, dt, non_integral, ports, i)) { return reject_tick(); }

    float output;
    if (!calc_output_candidate(non_integral + i.value_, dt, next_ramp,
                               output, next_status.out_saturated_)) { return reject_tick(); }

    next_status.i_frozen_ = i.is_frozen_;
    next_status.i_saturated_ = i.is_saturated_;
    next_status.i_blocked_ = i.is_blocked_;

    // Store the selected integral, history and observation snapshot.
    d_filter_ = next_filter;
    ramp_out_ = next_ramp;
    integral_ = i.value_;
    error_prev_ = error;
    measure_prev_ = measure;
    last_output_ = output;

    state_.error_ = error;
    state_.p_term_ = p_term;
    state_.d_term_ = d_term;
    state_.integral_ = integral_;
    state_.output_ = output;
    state_.ff_term_ = ff_term;
    status_ = next_status;
    return output;
}

float PID::reject_tick() {
    input_fault_ = true;
    return last_output_;
}

void PID::reset() {
    integral_ = 0.0f;
    error_prev_ = 0.0f;
    measure_prev_ = 0.0f;
    last_output_ = 0.0f;
    d_filter_.reset();
    ramp_out_.reset();
    state_ = State();
    status_ = Status();
    // Reset cannot repair immutable invalid configuration.
    input_fault_ = !config_valid();
}

void PID::set_integral(float x) {
    if (!config_valid() || !std::isfinite(x)) {
        input_fault_ = true;
        return;
    }
    integral_ = constrainf(x, cfg_.limits_.i_range_);
}

void PID::set_gains(const Gains &g) {
    // Reject the whole group, preserving all previously accepted gains.
    if (!gains_valid(g)) {
        input_fault_ = true;
        return;
    }
    cfg_.gains_ = g;
}

bool PID::initialize(const InitialState &initial) {
    // Validate before changing any control state.
    const float p_term = cfg_.gains_.kp_ * initial.error_prev_;
    const bool finite = std::isfinite(initial.error_prev_)
        && std::isfinite(initial.measure_prev_)
        && std::isfinite(initial.integral_)
        && std::isfinite(initial.d_filter_output_)
        && std::isfinite(initial.output_)
        && std::isfinite(p_term);

    // Reject out-of-range seeds instead of silently clamping them.
    if (!config_valid() || !finite
        || constrainf(initial.integral_, cfg_.limits_.i_range_) != initial.integral_
        || constrainf(initial.output_, cfg_.limits_.out_range_) != initial.output_) {

        input_fault_ = true;
        return false;
    }

    // Seed the history used by the next calculation.
    integral_ = initial.integral_;
    error_prev_ = initial.error_prev_;
    measure_prev_ = initial.measure_prev_;
    last_output_ = initial.output_;
    d_filter_.set_state(initial.d_filter_output_);
    ramp_out_.set_state(initial.output_);

    // Publish the initialized state; no tick has been calculated.
    state_.error_ = initial.error_prev_;
    state_.p_term_ = p_term;
    state_.d_term_ = initial.d_filter_output_;
    state_.integral_ = initial.integral_;
    state_.output_ = initial.output_;
    state_.ff_term_ = 0.0f;
    status_ = Status();

    // Keep the sticky fault until reset().
    return true;
}

const State &PID::get_state() const {
    return state_;
}

}  // namespace ctl::pid
