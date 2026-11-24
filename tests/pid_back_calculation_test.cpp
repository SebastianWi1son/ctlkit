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
        && a.dt_rejected_ == b.dt_rejected_;
}

void configuration() {
    CHECK(Tunings{}.back_calculation_Tt_ == 0.0f);
    for (float bad : {-0.125f, std::numeric_limits<float>::quiet_NaN(),
                      std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()}) {
        PID pid(Config{}.back_calculation_Tt(bad));
        CHECK(pid.configuration_error() == Error::invalid_configuration && pid.input_fault());
        CHECK(pid.solve(0.5f, 0.0f, 0.125f).error_ == Error::invalid_configuration);
        pid.reset();
        CHECK(pid.input_fault());
    }
}

void unwind() {
    for (float sign : {-1.0f, 1.0f}) {
        for (int mode : {0, 1, 2}) {
            Config cfg = Config{}.out_range(1.0f).back_calculation_Tt(0.125f);
            if (mode == 1) { cfg.thresh_i_sep(0.25f); }
            if (mode == 2) { cfg.conditional_integration(true).ki(4.0f); }
            PID pid(cfg), disabled(Config{}.out_range(1.0f));
            pid.set_integral(sign * 4.0f);
            disabled.set_integral(sign * 4.0f);
            CHECK(pid.solve(sign, 0.0f, 0.125f).error_ == Error::none);
            float previous = std::fabs(pid.get_state().integral_);
            for (int tick = 0; tick < 12; ++tick) {
                CHECK(pid.solve(sign, 0.0f, 0.125f).error_ == Error::none);
                const float current = std::fabs(pid.get_state().integral_);
                // Convex feedback towards the limit cannot cross it or grow.
                CHECK(current < previous && current >= 1.0f);
                CHECK(pid.get_state().output_ == sign);
                CHECK(pid.status().i_frozen_ == (mode == 1));
                CHECK(pid.status().i_blocked_ == (mode == 2));
                CHECK(!pid.status().i_saturated_);
                previous = current;
                CHECK(disabled.solve(sign, 0.0f, 0.125f).error_ == Error::none);
                // With zero Ki and feedback disabled, injection is invariant.
                CHECK(disabled.get_state().integral_ == sign * 4.0f);
            }
        }
    }
    // With no output restriction there is no feedback residual. Both histories
    // must remain exactly equivalent; numerical values are checked by CSVs.
    Config cfg = Config{}.kp(1.0f).ki(2.0f).kd(0.5f).d_filter_Tf(0.125f);
    PID plain(cfg), corrected(cfg.back_calculation_Tt(0.125f));
    for (float command : {0.5f, 0.25f, -0.5f, 0.75f, 0.0f}) {
        const auto a = plain.solve(command, 0.25f, 0.125f);
        const auto b = corrected.solve(command, 0.25f, 0.125f);
        CHECK(a.error_ == Error::none && b.error_ == Error::none && a.value_ == b.value_);
        CHECK(same_state(plain.get_state(), corrected.get_state()));
        CHECK(same_status(plain.status(), corrected.status()));
    }
}

void rejection() {
    const float largest = std::numeric_limits<float>::max();
    // The feedback candidate can overflow by binary32 rounding alone. With
    // I=s*(2^23+3)*2^103 and P=-s*FLT_MAX, request=-s*(3*2^23-5)*2^103 is an odd
    // multiple of half an ulp; ties-to-even rounds it to -s*12582910*2^104.
    // alpha=dt/(Tt+dt)=1 because 2^-30 is below half an ulp of 1/8, so the
    // exact candidate is s*(2^25-1)*2^103 = s*(FLT_MAX+ulp/2), which rounds to
    // infinity. A finite output clamp must not conceal that invalid correction.
    for (float sign : {1.0f, -1.0f}) {
        const Config cfg = Config{}.kp(1.0f).out_range(LimitMode::zero)
            .back_calculation_Tt(std::ldexp(1.0f, -30));
        PID pid(cfg);
        CHECK(pid.initialize(InitialState{0.0f, 0.0f, sign * std::ldexp(8388611.0f, 103), 0.0f, 0.0f}));
        PID reference = pid;
        const State state = pid.get_state();
        const Status status = pid.status();
        const auto failed = pid.solve(-sign * largest, 0.0f, 0.125f);
        CHECK(failed.error_ == Error::numerical_failure && failed.value_ == state.output_);
        CHECK(pid.input_fault() && same_state(state, pid.get_state()) && same_status(status, pid.status()));
        // Repair only gains, so future equivalence also checks hidden history.
        const Gains safe{1.0f, 0.0f, 0.0f};
        pid.set_gains(safe);
        reference.set_gains(safe);
        const auto a = pid.solve(0.5f, 0.0f, 0.125f);
        const auto b = reference.solve(0.5f, 0.0f, 0.125f);
        CHECK(a.error_ == b.error_ && a.value_ == b.value_);
        CHECK(same_state(pid.get_state(), reference.get_state()));
        CHECK(same_status(pid.status(), reference.status()));
    }
}

int main() {
    configuration();
    unwind();
    rejection();
    std::printf("PID back calculation: %d failures\n", failures);
    return failures ? 1 : 0;
}
