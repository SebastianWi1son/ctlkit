#include "pid/solver/pid_solver.hpp"

#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <limits>

using namespace ctl::pid;
int failures = 0;
#define CHECK(condition) do { if (!(condition)) { \
    std::printf("FAIL line %d: %s\n", __LINE__, #condition); ++failures; \
} } while (false)

bool same_state(const State &a, const State &b) {
    return a.error_ == b.error_ && a.p_term_ == b.p_term_ && a.integral_ == b.integral_
        && a.d_term_ == b.d_term_ && a.output_ == b.output_ && a.ff_term_ == b.ff_term_;
}

bool same_status(const Status &a, const Status &b) {
    return a.out_saturated_ == b.out_saturated_ && a.i_saturated_ == b.i_saturated_
        && a.i_frozen_ == b.i_frozen_ && a.i_blocked_ == b.i_blocked_
        && a.dt_rejected_ == b.dt_rejected_ && a.tracking_ == b.tracking_;
}

void balance_and_resume() {
    const Config cfg = Config{}.kp(2.0f).ki(4.0f).kd(0.5f).d_filter_Tf(0.125f)
        .thresh_i_sep(0.125f).conditional_integration(true).max_rate_out(0.125f)
        .out_range(2.0f).i_range(4.0f).back_calculation_Tt(0.125f);
    PID pid(cfg);
    Ports ports;
    ports.tracking_ = true;
    ports.limit_pos_ = ports.limit_neg_ = true;
    ports.feedforward_ = 0.125f;
    const float derivative = 0.25f;
    ports.meas_dot_ = &derivative;
    for (float actual : {-0.5f, 0.5f, -0.25f, 0.25f, 0.0f}) {
        ports.tracking_output_ = actual;
        const auto result = pid.solve(0.5f, 0.0f, 0.125f, &ports);
        CHECK(result.error_ == Error::none && result.value_ == actual);
        const auto &state = pid.get_state();
        // Analytic balance identity on prescribed exact dyadic inputs, not
        // hand-authored numerical outputs or DUT-generated future inputs.
        CHECK(state.integral_ + state.p_term_ + state.d_term_ + state.ff_term_ == actual);
        CHECK(pid.status().tracking_ && !pid.status().i_frozen_ && !pid.status().i_blocked_);
        CHECK(!pid.status().i_saturated_ && !pid.status().out_saturated_);
    }
    const auto state = pid.get_state();
    const auto status = pid.status();
    CHECK(pid.solve(0.5f, 0.0f, std::numeric_limits<float>::quiet_NaN(), &ports).error_ == Error::invalid_dt);
    CHECK(same_state(state, pid.get_state()) && same_status(status, pid.status()));
    CHECK(pid.initialize(InitialState{}));
    CHECK(!pid.status().tracking_);
    pid.reset();
    CHECK(!pid.status().tracking_ && !pid.input_fault());

    // Actual applied output is already executed; tracking bypasses the
    // controller's ramp and aligns its output history for the next control tick.
    PID ramp(Config{}.max_rate_out(1.0f));
    Ports applied;
    applied.tracking_ = true;
    applied.tracking_output_ = 0.75f;
    CHECK(ramp.solve(0.0f, 0.0f, 0.125f, &applied).value_ == applied.tracking_output_);
    CHECK(ramp.solve(0.0f, 0.0f, 0.125f).value_ == applied.tracking_output_);
    CHECK(!ramp.status().tracking_);

    // Tracking has no error-integral step, even when the unused normal
    // integral increment would overflow. Active P/D/FF/balance still checked.
    PID large(Config{}.kp(1.0f).ki(std::numeric_limits<float>::max()));
    CHECK(large.solve(8.0f, 0.0f, 0.5f, &applied).error_ == Error::none);
}

void separation_memory() {
    PID pid(Config{}.ki(4.0f).thresh_i_sep(1.0f).thresh_i_resume(0.75f).i_sep_hysteresis(true));
    CHECK(pid.solve(1.25f, 0.0f, 0.125f).error_ == Error::none && pid.status().i_frozen_);
    Ports applied;
    applied.tracking_ = true;
    applied.tracking_output_ = 0.5f;
    CHECK(pid.solve(0.5f, 0.0f, 0.125f, &applied).error_ == Error::none);
    CHECK(pid.status().tracking_ && !pid.status().i_frozen_);
    CHECK(pid.solve(0.875f, 0.0f, 0.125f).error_ == Error::none && pid.status().i_frozen_);
    CHECK(!pid.status().tracking_);
}

void rejection() {
    for (int scenario : {0, 1, 2, 3, 4}) {
        const float largest = std::numeric_limits<float>::max();
        Config cfg = Config{}.kp(1.0f).ki(2.0f).kd(0.5f).d_filter_Tf(0.125f);
        if (scenario == 0) { cfg.out_range(0.5f); }
        if (scenario == 1) { cfg.i_range(0.125f); }
        PID pid(cfg);
        CHECK(pid.solve(0.25f, 0.0f, 0.125f).error_ == Error::none);
        if (scenario == 4) { pid.set_gains(Gains{largest, 2.0f, 0.5f}); }
        PID reference = pid;
        const auto state = pid.get_state();
        const auto status = pid.status();
        Ports applied;
        applied.tracking_ = true;
        applied.tracking_output_ = scenario == 0 ? 1.0f : scenario == 1 ? 0.5f : scenario == 4 ? -largest
            : scenario == 2 ? std::numeric_limits<float>::quiet_NaN() : std::numeric_limits<float>::infinity();
        const auto result = pid.solve(scenario == 4 ? 1.0f : 0.0f, 0.0f, 0.125f, &applied);
        const Error error = scenario < 2 ? Error::tracking_unreachable : scenario == 4
            ? Error::numerical_failure : Error::invalid_input;
        CHECK(result.error_ == error && result.value_ == state.output_ && pid.input_fault());
        CHECK(same_state(state, pid.get_state()) && same_status(status, pid.status()));
        if (scenario == 4) {
            pid.set_gains(cfg.gains_);
            reference.set_gains(cfg.gains_);
        }
        const auto a = pid.solve(0.25f, 0.0f, 0.125f);
        const auto b = reference.solve(0.25f, 0.0f, 0.125f);
        CHECK(a.error_ == Error::none && a.value_ == b.value_);
        CHECK(same_state(pid.get_state(), reference.get_state()) && same_status(pid.status(), reference.status()));
    }
    Ports inactive;
    inactive.tracking_output_ = std::numeric_limits<float>::quiet_NaN();
    PID plain(Config{});
    CHECK(plain.solve(0.5f, 0.0f, 0.125f, &inactive).error_ == Error::none);
}

int main() {
    balance_and_resume();
    separation_memory();
    rejection();
    std::printf("PID tracking: %d failures\n", failures);
    return failures ? 1 : 0;
}
