#include "pid/solver/pid_solver.hpp"
#include "pid/core/terms/integral.hpp"

#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <limits>

using namespace ctl::pid;
int failures = 0;
#define CHECK(condition) do { if (!(condition)) { \
    std::printf("FAIL line %d: %s\n", __LINE__, #condition); ++failures; \
} } while (false)

Config config(bool enabled = true, float resume = 0.75f) {
    return Config{}.ki(8.0f).thresh_i_sep(1.0f).thresh_i_resume(resume).i_sep_hysteresis(enabled);
}

bool same_state(const State &a, const State &b) {
    return a.error_ == b.error_ && a.p_term_ == b.p_term_ && a.integral_ == b.integral_
        && a.d_term_ == b.d_term_ && a.output_ == b.output_ && a.ff_term_ == b.ff_term_;
}

bool same_status(const Status &a, const Status &b) {
    return a.out_saturated_ == b.out_saturated_ && a.i_saturated_ == b.i_saturated_
        && a.i_frozen_ == b.i_frozen_ && a.i_blocked_ == b.i_blocked_
        && a.dt_rejected_ == b.dt_rejected_ && a.tracking_ == b.tracking_;
}

void normalized_configuration() {
    // Configuration reuse is the regression surface: a previous mode must not
    // leak into the next one. Numeric trajectories are checked by golden CSVs.
    const Config seed = Config{}.kp(1.0f).ki(8.0f).kd(0.5f).d_filter_Tf(0.125f)
        .out_range(-2.0f, 3.0f).i_range(-1.0f, 2.0f)
        .conditional_integration(true).back_calculation_Tt(0.125f).max_rate_out(1.0f);
    for (bool hysteresis : {false, true}) {
        for (float threshold : {1.0f, 0.0f, -1.0f}) {
            if (hysteresis && threshold <= 0.0f) { continue; }
            Config cfg = seed;
            cfg.integral_separation(2.0f, std::numeric_limits<float>::quiet_NaN());
            if (hysteresis) {
                cfg.integral_separation(threshold, 0.75f).kp(1.0f);
            } else {
                cfg.integral_separation(threshold).kp(1.0f);
            }
            Config legacy = seed;
            legacy.thresh_i_sep(threshold).thresh_i_resume(hysteresis ? 0.75f : 0.0f)
                .i_sep_hysteresis(hysteresis);
            PID actual(cfg), equivalent(legacy);
            CHECK(actual.configuration_error() == Error::none);
            for (float command : {1.25f, 0.875f, 0.75f, -1.25f, -0.875f, -0.75f}) {
                const auto a = actual.solve(command, 0.0f, 0.125f);
                const auto b = equivalent.solve(command, 0.0f, 0.125f);
                CHECK(a.error_ == Error::none && a.error_ == b.error_ && a.value_ == b.value_);
                CHECK(same_state(actual.get_state(), equivalent.get_state()));
                CHECK(same_status(actual.status(), equivalent.status()));
            }
        }
    }
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float infinity = std::numeric_limits<float>::infinity();
    for (float bad : {nan, infinity, -infinity}) {
        CHECK(PID(Config{}.integral_separation(bad)).configuration_error() == Error::invalid_configuration);
    }
    for (float resume : {-0.125f, 1.0f, 1.125f, nan, infinity, -infinity}) {
        CHECK(PID(Config{}.integral_separation(1.0f, resume)).configuration_error() == Error::invalid_configuration);
    }
    for (float freeze : {0.0f, -1.0f, nan, infinity, -infinity}) {
        CHECK(PID(Config{}.integral_separation(freeze, 0.0f)).configuration_error() == Error::invalid_configuration);
    }
    CHECK(PID(Config{}.integral_separation(1.0f, 0.0f)).configuration_error() == Error::none);
    // Existing setters still affect only their named field, including after a
    // combined call. They must not acquire implicit mode changes.
    PID frozen(Config{}.ki(8.0f).integral_separation(2.0f, 0.75f).thresh_i_sep(1.0f));
    CHECK(frozen.solve(1.25f, 0.0f, 0.125f).error_ == Error::none && frozen.status().i_frozen_);
    CHECK(frozen.solve(0.875f, 0.0f, 0.125f).error_ == Error::none && frozen.status().i_frozen_);
    CHECK(PID(Config{}.integral_separation(1.0f, 0.75f).thresh_i_resume(1.0f))
        .configuration_error() == Error::invalid_configuration);
    PID single(Config{}.ki(8.0f).integral_separation(1.0f, 0.75f).i_sep_hysteresis(false));
    CHECK(single.solve(1.25f, 0.0f, 0.125f).error_ == Error::none && single.status().i_frozen_);
    CHECK(single.solve(0.875f, 0.0f, 0.125f).error_ == Error::none && !single.status().i_frozen_);
}

void invalid_configuration() {
    for (float resume : {-0.125f, 1.0f, 1.125f, std::numeric_limits<float>::quiet_NaN(),
                         std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()}) {
        PID pid(config(true, resume));
        CHECK(pid.configuration_error() == Error::invalid_configuration && pid.input_fault());
        CHECK(pid.solve(0.5f, 0.0f, 0.125f).error_ == Error::invalid_configuration);
    }
    for (float high : {0.0f, -1.0f, std::numeric_limits<float>::quiet_NaN(),
                       std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()}) {
        CHECK(PID(config().thresh_i_sep(high)).configuration_error() == Error::invalid_configuration);
    }
    for (float resume : {-0.125f, std::numeric_limits<float>::quiet_NaN(),
                         std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()}) {
        CHECK(PID(config(false, resume)).configuration_error() == Error::invalid_configuration);
    }
    CHECK(PID(config(true, 0.0f)).configuration_error() == Error::none);
    CHECK(PID(config(false, 1.125f)).configuration_error() == Error::none);
    for (float high : {0.0f, -1.0f}) {
        PID pid(config(false).thresh_i_sep(high));
        CHECK(pid.solve(1.25f, 0.0f, 0.125f).error_ == Error::none && !pid.status().i_frozen_);
    }
    History previous;
    previous.integral_frozen_ = true;
    CHECK(detail::integral_allowed(config(false).tunings_, previous, 0.875f));
    CHECK(!Tunings{}.i_sep_hysteresis_ && !History{}.integral_frozen_);
}

void adjacent_boundaries() {
    for (bool frozen : {false, true}) {
        History previous;
        previous.integral_frozen_ = frozen;
        const float endpoint = frozen ? 0.75f : 1.0f;
        for (float sign : {-1.0f, 1.0f}) {
            // Inclusive endpoint and its immediate binary32 neighbors.
            CHECK(detail::integral_allowed(config().tunings_, previous, sign * endpoint));
            CHECK(detail::integral_allowed(config().tunings_, previous, sign * std::nextafter(endpoint, 0.0f)));
            CHECK(!detail::integral_allowed(config().tunings_, previous, sign * std::nextafter(endpoint, 2.0f)));
        }
    }
}

void precedence_and_lifecycle() {
    for (float sign : {-1.0f, 1.0f}) {
        Ports ports;
        ports.limit_pos_ = sign > 0.0f;
        ports.limit_neg_ = sign < 0.0f;
        PID blocked(config().conditional_integration(true));
        CHECK(blocked.solve(sign * 0.5f, 0.0f, 0.125f, &ports).error_ == Error::none);
        CHECK(blocked.status().i_blocked_ && !blocked.status().i_frozen_);
        CHECK(blocked.solve(sign * 0.875f, 0.0f, 0.125f, &ports).error_ == Error::none);
        CHECK(blocked.status().i_blocked_ && !blocked.status().i_frozen_);
        PID frozen(config().conditional_integration(true).i_range(LimitMode::zero));
        CHECK(frozen.solve(sign * 1.25f, 0.0f, 0.125f, &ports).error_ == Error::none);
        CHECK(frozen.status().i_frozen_ && !frozen.status().i_blocked_ && !frozen.status().i_saturated_);
        CHECK(frozen.solve(sign * 0.875f, 0.0f, 0.125f, &ports).error_ == Error::none);
        CHECK(frozen.status().i_frozen_ && !frozen.status().i_blocked_ && !frozen.status().i_saturated_);
    }
    PID pid(config());
    CHECK(pid.solve(1.25f, 0.0f, 0.125f).error_ == Error::none && pid.status().i_frozen_);
    pid.set_integral(0.25f);
    pid.set_gains(Gains{1.0f, 8.0f, 0.5f});
    CHECK(pid.solve(0.875f, 0.0f, 0.125f).error_ == Error::none && pid.status().i_frozen_);
    const State state = pid.get_state();
    const Status status = pid.status();
    InitialState bad;
    bad.error_prev_ = std::numeric_limits<float>::quiet_NaN();
    CHECK(!pid.initialize(bad));
    CHECK(same_state(state, pid.get_state()) && same_status(status, pid.status()));
    CHECK(pid.solve(0.875f, 0.0f, 0.125f).error_ == Error::none && pid.status().i_frozen_);
    CHECK(pid.initialize(InitialState{}));
    CHECK(pid.solve(0.875f, 0.0f, 0.125f).error_ == Error::none && !pid.status().i_frozen_);
    CHECK(pid.solve(1.25f, 0.0f, 0.125f).error_ == Error::none && pid.status().i_frozen_);
    pid.reset();
    CHECK(pid.solve(0.875f, 0.0f, 0.125f).error_ == Error::none && !pid.status().i_frozen_);
}

void failed_ticks() {
    // Accepted-history equivalence is a property, not a numerical oracle.
    // Numerical values are independently verified by pid_hysteresis_* CSVs.
    for (bool was_frozen : {false, true}) {
        for (int failure : {0, 1, 2, 3}) {
            PID pid(config().kp(1.0f).kd(0.5f).d_filter_Tf(0.125f));
            CHECK(pid.solve(was_frozen ? 1.5f : 0.75f, 0.25f, 0.125f).error_ == Error::none);
            if (failure == 3) { pid.set_integral(std::numeric_limits<float>::max()); }
            PID reference = pid;
            const State state = pid.get_state();
            const Status status = pid.status();
            Ports ports;
            float dt = 0.125f;
            if (failure == 0) { dt = std::numeric_limits<float>::quiet_NaN(); }
            if (failure == 1) { ports.feedforward_ = std::numeric_limits<float>::infinity(); }
            if (failure == 2) { pid.set_gains(Gains{std::numeric_limits<float>::max(), 8.0f, 0.5f}); }
            if (failure == 3) { ports.feedforward_ = std::numeric_limits<float>::max(); }
            const float command = failure == 2 ? 2.25f : was_frozen ? 0.75f : 1.5f;
            const auto result = pid.solve(command, 0.25f, dt, &ports);
            const Error expected = failure == 0 ? Error::invalid_dt : failure == 1 ? Error::invalid_input
                : Error::numerical_failure;
            CHECK(result.error_ == expected && result.value_ == state.output_ && pid.input_fault());
            CHECK(same_state(state, pid.get_state()) && same_status(status, pid.status()));
            if (failure == 2) { pid.set_gains(Gains{1.0f, 8.0f, 0.5f}); }
            const auto actual = pid.solve(1.125f, 0.25f, 0.125f);
            const auto equivalent = reference.solve(1.125f, 0.25f, 0.125f);
            CHECK(actual.error_ == Error::none && actual.value_ == equivalent.value_);
            CHECK(same_state(pid.get_state(), reference.get_state()));
            CHECK(same_status(pid.status(), reference.status()));
            CHECK(pid.status().i_frozen_ == was_frozen);
        }
    }
}

int main() {
    normalized_configuration();
    invalid_configuration();
    adjacent_boundaries();
    precedence_and_lifecycle();
    failed_ticks();
    std::printf("PID hysteresis: %d failures\n", failures);
    return failures ? 1 : 0;
}
