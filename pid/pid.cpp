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
    if (!config_valid() || !is_finite(cmd) || !is_finite(measure) || !is_finite(dt)) {
        return reject_tick();
    }

    // External ports injection
    const float *meas_dot = (ports != nullptr) ? ports->meas_dot_ : nullptr;
    if (meas_dot != nullptr && !is_finite(*meas_dot)) { return reject_tick(); }

    const float ff_term = (ports != nullptr) ? ports->feedforward_ : 0.0f;
    if (!is_finite(ff_term)) { return reject_tick(); }

    // dt gating
    Status next_status;
    next_status.dt_rejected_ = (dt < 1e-9f || dt > 0.5f);
    if (next_status.dt_rejected_) { dt = 0.001f; }

    // Advance local candidates; a rejected tick leaves all history untouched.
    signal::LPF next_filter = d_filter_;
    signal::Ramp next_ramp = ramp_out_;
    // --- p_term & d_term ---
    const float error = cmd - measure;
    const float p_term = cfg_.gains_.kp_ * error;
    float d_term;
    if (!is_finite(error) || !is_finite(p_term)
        || !calc_derivative(measure, dt, meas_dot, next_filter, d_term)) {
        return reject_tick();
    }
    // --- pd term ---
    const float pd_term = p_term + d_term;
    if (!is_finite(pd_term)) { return reject_tick(); }
    // Preserve the original arithmetic when feedforward is zero.

    // --- non_integral (ff_term included) ---
    float non_integral = pd_term;
    if (ff_term != 0.0f) {
        non_integral += ff_term;
        if (!is_finite(non_integral)) { return reject_tick(); }
    }

    IntegralResult i{};
    if (!calc_integral_candidate(error, dt, non_integral, ports, i)) { return reject_tick(); }

    float output;
    if (!calc_output_candidate(non_integral + i.value_, dt, next_ramp,
                               output, next_status.out_saturated_)) {
        return reject_tick();
    }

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

bool PID::calc_integral_candidate(float error, float dt, float non_integral,
                                 const Ports *ports, IntegralResult &result) const {
    const float error_sum = error + error_prev_;
    const float delta_i = cfg_.gains_.ki_ * dt * 0.5f * error_sum;
    const float candidate = integral_ + delta_i;
    if (!is_finite(error_sum) || !is_finite(delta_i) || !is_finite(candidate)) {
        return false;
    }

    const float limited = constrainf(candidate, cfg_.limits_.i_range_);
    const bool accept = (cfg_.tunings_.thresh_i_sep_ <= 0.0f
        || fabs(error) <= cfg_.tunings_.thresh_i_sep_);

    bool blocked = false;
    if (accept && cfg_.tunings_.conditional_integration_) {
        bool limit_pos = ports != nullptr && ports->limit_pos_;
        bool limit_neg = ports != nullptr && ports->limit_neg_;

        // Include feedforward before considering this increment.
        const float base_output = non_integral + integral_;
        if (!is_finite(base_output)) {
            return false;
        }

        const LimitRange &range = cfg_.limits_.out_range_;
        if (range.enabled_) {
            limit_pos = limit_pos || base_output >= range.upper_;
            limit_neg = limit_neg || base_output <= range.lower_;
        }

        blocked = (limit_pos && delta_i > 0.0f)
               || (limit_neg && delta_i < 0.0f);
    }

    result.value_ = accept && !blocked ? limited : integral_;
    result.is_frozen_ = !accept;
    result.is_saturated_ = accept && !blocked && (limited != candidate);
    result.is_blocked_ = blocked;
    return true;
}

bool PID::calc_output_candidate(float requested, float dt, signal::Ramp &ramp,
                               float &output, bool &saturated) const {
    // Validate before clamping: saturation must not hide arithmetic overflow.
    if (!is_finite(requested)) { return false; }
    const float limited = constrainf(requested, cfg_.limits_.out_range_);
    output = limited;
    if (cfg_.tunings_.max_rate_out_ > 0.0f) {
        const float step = cfg_.tunings_.max_rate_out_ * dt;
        if (!is_finite(step) || !is_finite(last_output_ + step)
            || !is_finite(last_output_ - step)) {
            return false;
        }
        output = ramp.calc(limited, dt);
    } else {
        // Disabled means direct output, without artificial large-rate bounds.
        ramp.set_state(limited);
    }
    if (!is_finite(output)) { return false; }
    saturated = (limited != requested);
    return true;
}

float PID::reject_tick() {
    input_fault_ = true;
    return last_output_;
}

bool PID::calc_derivative(float measure, float dt, const float *meas_dot,
                          signal::LPF &filter, float &term) const {
    float raw;
    if (meas_dot != nullptr) {
        raw = -cfg_.gains_.kd_ * (*meas_dot);
    } else {
        const float difference = measure - measure_prev_;
        const float factor = -cfg_.gains_.kd_ * (1.0f / dt);
        if (!is_finite(difference) || !is_finite(factor)) { return false; }
        raw = factor * difference;
    }
    if (!is_finite(raw)) { return false; }
    term = filter.calc(raw, dt);
    return is_finite(term);
}

bool PID::gains_valid(const Gains &g) {
    return is_finite(g.kp_) && is_finite(g.ki_) && is_finite(g.kd_);
}

bool PID::config_valid() const {
    const Limits &l = cfg_.limits_;
    const Tunings &t = cfg_.tunings_;
    return gains_valid(cfg_.gains_)
        && range_valid(l.out_range_) && range_valid(l.i_range_)
        && is_finite(t.thresh_i_sep_) && is_finite(t.max_rate_out_)
        && is_finite(t.d_filter_Tf_) && t.d_filter_Tf_ >= 0.0f;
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
    if (!config_valid() || !is_finite(x)) {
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
    const bool finite = is_finite(initial.error_prev_)
        && is_finite(initial.measure_prev_)
        && is_finite(initial.integral_)
        && is_finite(initial.d_filter_output_)
        && is_finite(initial.output_)
        && is_finite(p_term);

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

float PID::fabs(float val) {
    return (val > 0.0f) ? val : -val;
}

float PID::constrainf(float val, const LimitRange &range) {
    if (!range.enabled_) { return val; }
    if (val > range.upper_) { return range.upper_; }
    if (val < range.lower_) { return range.lower_; }
    return val;
}

bool PID::range_valid(const LimitRange &range) {
    if (!is_finite(range.lower_) || !is_finite(range.upper_)) { return false; }
    // Zero must remain a valid construction/reset state.
    return !range.enabled_ || (range.lower_ <= 0.0f && range.upper_ >= 0.0f);
}

bool PID::is_finite(float x) {
    return (x == x) && (x <= 3.402823466e+38f) && (x >= -3.402823466e+38f);
}

}  // namespace ctl::pid
