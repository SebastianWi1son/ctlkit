#pragma once

#include "pid/pid_types.hpp"
#include "signal/lpf/core/lpf.hpp"
#include "signal/ramp/core/ramp.hpp"

#if defined(__cplusplus) && __cplusplus >= 201703L
#  define CTL_NODISCARD [[nodiscard]]
#elif defined(__GNUC__) || defined(__clang__)
#  define CTL_NODISCARD __attribute__((warn_unused_result))
#else
#  define CTL_NODISCARD
#endif

// Contract: docs/public/spec/pid.md. Supporting types: pid/pid_types.hpp.

namespace ctl::pid {

class PID {
public:
    explicit PID(const Config &cfg);
    CTL_NODISCARD float calc(float cmd, float measure, float dt, const Ports *ports = nullptr);
    void reset();
    void set_integral(float x);
    void set_gains(const Gains &g);
    CTL_NODISCARD bool initialize(const InitialState &initial);
    const State &get_state() const;
    Status status() const { return status_; }
    bool input_fault() const { return input_fault_; }   // Reset clears the fault only with valid configuration.

private:
    struct IntegralResult {
        float value_;
        bool is_frozen_;
        bool is_saturated_;
        bool is_blocked_;
    };

    bool calc_integral_candidate(float error, float dt, float non_integral,
                                 const Ports *ports, IntegralResult &result) const;
    bool calc_derivative(float measure, float dt, const float *meas_dot,
                         signal::lpf::LPF &filter, float &term) const;
    bool calc_output_candidate(float requested, float dt, signal::ramp::Ramp &ramp,
                               float &output, bool &saturated) const;
    float reject_tick();
    bool config_valid() const;
    static bool gains_valid(const Gains &g);

    // Math helpers.
    static float fabs(float val);
    static float constrainf(float val, const LimitRange &range);
    static bool range_valid(const LimitRange &range);
    static bool is_finite(float x);
    // Configuration and control history.
    Config cfg_;
    float integral_;
    float error_prev_;
    float measure_prev_;
    float last_output_;
    // Last observation and sticky fault.
    State state_;
    Status status_;
    bool input_fault_ = false;
    // Stateful signal processing.
    signal::lpf::LPF d_filter_;
    signal::ramp::Ramp ramp_out_;
};


}  // namespace ctl::pid
