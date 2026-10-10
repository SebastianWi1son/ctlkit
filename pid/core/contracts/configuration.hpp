#pragma once

// Algorithm configuration. Only gains may be changed through PID::set_gains.
// Public fields and builder semantics follow docs/public/spec/pid.md.
namespace ctl::pid {

struct Gains {
    float kp_ = 0.0f;
    float ki_ = 0.0f;
    float kd_ = 0.0f;
};

enum class LimitMode {
    unlimited,
    zero
};

struct LimitRange {
    bool enabled_ = false;
    float lower_ = 0.0f;
    float upper_ = 0.0f;
};

struct Limits {
    LimitRange out_range_;
    LimitRange i_range_;
};

struct Tunings {
    float thresh_i_sep_ = 0.0f;
    float max_rate_out_ = 0.0f; // Nonpositive disables the PID output ramp.
    float d_filter_Tf_ = 0.0f;
    bool conditional_integration_ = false; // Reject increments into a limited output direction.
    float thresh_i_resume_ = 0.0f;
    bool i_sep_hysteresis_ = false;
    float back_calculation_Tt_ = 0.0f; // Seconds; zero disables feedback correction.
};

struct Config {
    Gains gains_;
    Limits limits_;
    Tunings tunings_;

    // Named setters preserve Config as a C++17 aggregate.
    // Numeric zero fixes the range at zero; LimitMode::unlimited disables it.
    Config &kp(float v)           { gains_.kp_ = v;             return *this; }
    Config &ki(float v)           { gains_.ki_ = v;             return *this; }
    Config &kd(float v)           { gains_.kd_ = v;             return *this; }
    Config &out_range(float magnitude) {
        return out_range(-magnitude, magnitude);
    }
    Config &out_range(float lower, float upper) {
        limits_.out_range_ = {true, lower, upper};
        return *this;
    }
    Config &out_range(LimitMode mode) {
        if (mode == LimitMode::zero) { return out_range(0.0f, 0.0f); }
        if (mode == LimitMode::unlimited) {
            limits_.out_range_ = {};
            return *this;
        }
        // Preserve an invalid mode as invalid configuration.
        return out_range(1.0f, -1.0f);
    }
    Config &i_range(float magnitude) {
        return i_range(-magnitude, magnitude);
    }
    Config &i_range(float lower, float upper) {
        limits_.i_range_ = {true, lower, upper};
        return *this;
    }
    Config &i_range(LimitMode mode) {
        if (mode == LimitMode::zero) { return i_range(0.0f, 0.0f); }
        if (mode == LimitMode::unlimited) {
            limits_.i_range_ = {};
            return *this;
        }
        // Preserve an invalid mode as invalid configuration.
        return i_range(1.0f, -1.0f);
    }
    Config &thresh_i_sep(float v) { tunings_.thresh_i_sep_ = v; return *this; }
    Config &max_rate_out(float v) { tunings_.max_rate_out_ = v; return *this; }
    Config &d_filter_Tf(float v)  { tunings_.d_filter_Tf_ = v;  return *this; }
    Config &conditional_integration(bool v) { tunings_.conditional_integration_ = v; return *this; }
    Config &thresh_i_resume(float v) { tunings_.thresh_i_resume_ = v; return *this; }
    Config &i_sep_hysteresis(bool enabled) { tunings_.i_sep_hysteresis_ = enabled; return *this; }
    Config &back_calculation_Tt(float v) { tunings_.back_calculation_Tt_ = v; return *this; }
    Config &integral_separation(float threshold) {
        return integral_separation(threshold, 0.0f).i_sep_hysteresis(false);
    }
    Config &integral_separation(float threshold_freeze, float threshold_resume) {
        return thresh_i_sep(threshold_freeze).thresh_i_resume(threshold_resume).i_sep_hysteresis(true);
    }
};

}
