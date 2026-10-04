#include "ctl/pid.hpp"

namespace ctl {

PID::PID(const PIDConfig &cfg)
    : cfg_(cfg),
      integral_(0.0f), error_prev_(0.0f), measure_prev_(0.0f), last_output_(0.0f),
      d_filter_(cfg.tunings_.d_filter_Tf_),
      // PID disables the ramp with an effectively unlimited rate.
      ramp_out_((cfg.tunings_.max_rate_out_ > 0.0f)
                    ? cfg.tunings_.max_rate_out_ : 3.402823466e+38f) {}

float PID::calc(float cmd, float measure, float dt, const PIDPorts *ports) {
    // Reject non-finite inputs before updating control state.
    if (!is_finite(cmd) || !is_finite(measure) || !is_finite(dt)) {
        input_fault_ = true;
        return last_output_;
    }

    const float *meas_dot = (ports != nullptr) ? ports->meas_dot_ : nullptr;
    if (meas_dot != nullptr && !is_finite(*meas_dot)) {
        input_fault_ = true;
        return last_output_;
    }

    PIDStatus next_status;
    next_status.dt_rejected_ = (dt < 1e-9f || dt > 0.5f);
    if (next_status.dt_rejected_) { dt = 0.001f; }

    // Compute terms; only the derivative filter advances here.
    const float error = cmd - measure;
    const float p_term = cfg_.gains_.kp_ * error;
    const float d_term = update_derivative(measure, dt, meas_dot);
    const IntegralResult i = calc_integral_candidate(error, dt, p_term + d_term, ports);

    // Apply amplitude limits before the output ramp.
    const float requested = p_term + d_term + i.value_;
    const float limited = constrainf(requested, cfg_.limits_.limit_out_);
    const float output = ramp_out_.calc(limited, dt);

    next_status.i_frozen_ = i.frozen_;
    next_status.i_saturated_ = i.saturated_;
    next_status.out_saturated_ = (limited != requested);
    next_status.i_blocked_ = i.blocked_;

    // Store the selected integral, history and observation snapshot.
    // Filter and ramp states have already advanced.
    integral_ = i.value_;
    error_prev_ = error;
    measure_prev_ = measure;
    last_output_ = output;

    state_.error_ = error;
    state_.p_term_ = p_term;
    state_.d_term_ = d_term;
    state_.integral_ = integral_;
    state_.output_ = output;
    status_ = next_status;
    return output;
}

PID::IntegralResult PID::calc_integral_candidate(float error, float dt, float pd_term,
                                                const PIDPorts *ports) const {
    const float delta_i = cfg_.gains_.ki_ * dt * 0.5f * (error + error_prev_);
    const float candidate = integral_ + delta_i;
    const float limited = constrainf(candidate, cfg_.limits_.limit_i_);
    const bool accept = (cfg_.tunings_.thresh_i_sep_ <= 0.0f
        || fabs(error) <= cfg_.tunings_.thresh_i_sep_);

    bool blocked = false;
    if (accept && cfg_.tunings_.conditional_integration_) {
        bool limit_pos = ports != nullptr && ports->limit_pos_;
        bool limit_neg = ports != nullptr && ports->limit_neg_;

        // Use current P/D and the stored integral, before this increment.
        const float base_output = pd_term + integral_;
        const float limit = cfg_.limits_.limit_out_;
        if (limit > 0.0f) {
            limit_pos = limit_pos || base_output >= limit;
            limit_neg = limit_neg || base_output <= -limit;
        }
        blocked = (limit_pos && delta_i > 0.0f) || (limit_neg && delta_i < 0.0f);
    }

    IntegralResult result;
    result.value_ = accept && !blocked ? limited : integral_;
    result.frozen_ = !accept;
    result.saturated_ = accept && !blocked && (limited != candidate);
    result.blocked_ = blocked;
    return result;
}

float PID::update_derivative(float measure, float dt, const float *meas_dot) {
    const float inv_dt = 1.0f / dt;
    const float raw = (meas_dot != nullptr)
        ? -cfg_.gains_.kd_ * (*meas_dot)
        : -cfg_.gains_.kd_ * inv_dt * (measure - measure_prev_);
    return d_filter_.calc(raw, dt);
}

void PID::reset() {
    integral_ = 0.0f;
    error_prev_ = 0.0f;
    measure_prev_ = 0.0f;
    last_output_ = 0.0f;
    d_filter_.reset();
    ramp_out_.reset();
    state_ = PIDState();
    status_ = PIDStatus();
    input_fault_ = false;
}

void PID::set_integral(float x) {
    integral_ = constrainf(x, cfg_.limits_.limit_i_);
}

void PID::set_gains(const PIDGains &g) {
    cfg_.gains_ = g;
}

bool PID::initialize(const PIDInitialState &initial) {
    // Validate before changing any control state.
    const float p_term = cfg_.gains_.kp_ * initial.error_prev_;
    const bool finite = is_finite(initial.error_prev_)
        && is_finite(initial.measure_prev_)
        && is_finite(initial.integral_)
        && is_finite(initial.d_filter_output_)
        && is_finite(initial.output_)
        && is_finite(p_term);

    const bool valid_limits = is_finite(cfg_.limits_.limit_i_)
                           && is_finite(cfg_.limits_.limit_out_);

    // Reject out-of-range seeds instead of silently clamping them.
    if (!finite || !valid_limits
        || constrainf(initial.integral_, cfg_.limits_.limit_i_) != initial.integral_
        || constrainf(initial.output_, cfg_.limits_.limit_out_) != initial.output_) {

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
    status_ = PIDStatus();

    // Keep the sticky fault until reset().
    return true;
}

const PIDState &PID::get_state() const {
    return state_;
}

float PID::fabs(float val) {
    return (val > 0.0f) ? val : -val;
}

float PID::constrainf(float val, float limit) {
    if (limit <= 0.0f) { return val; }
    if (val > limit) { return limit; }
    if (val < -limit) { return -limit; }
    return val;
}

bool PID::is_finite(float x) {
    return (x == x) && (x <= 3.402823466e+38f) && (x >= -3.402823466e+38f);
}

}  // namespace ctl
