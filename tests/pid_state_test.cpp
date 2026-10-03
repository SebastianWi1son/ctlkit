#include <ctl/pid.hpp>

#include <cstdio>
#include <limits>

namespace {

int failures = 0;

#define CHECK(condition) \
    do { \
        if (!(condition)) { \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
            ++failures; \
        } \
    } while (0)

// Contract properties, not a second numerical oracle. Equivalent histories
// execute identical operations, so equality requires no floating tolerance.
bool same_state(const ctl::PIDState &a, const ctl::PIDState &b) {
    return a.error_ == b.error_ && a.p_term_ == b.p_term_
        && a.d_term_ == b.d_term_ && a.integral_ == b.integral_
        && a.output_ == b.output_;
}

bool same_status(const ctl::PIDStatus &a, const ctl::PIDStatus &b) {
    return a.out_saturated_ == b.out_saturated_
        && a.i_saturated_ == b.i_saturated_
        && a.i_frozen_ == b.i_frozen_
        && a.dt_rejected_ == b.dt_rejected_ && a.i_blocked_ == b.i_blocked_;
}

struct Input {
    float cmd;
    float measure;
    float dt;
};

// Fixed inputs never depend on controller output.
const Input sequence[] = {
    {2.0f, 0.5f, 0.125f},
    {0.75f, 0.5f, 0.0625f},
    {-1.0f, 0.25f, 0.125f},
    {0.25f, -0.25f, 0.0f},
};

ctl::PIDConfig stateful_config() {
    return ctl::PIDConfig{}.kp(2.0f).ki(4.0f).kd(0.5f)
        .limit_out(1.0f).limit_i(0.5f).thresh_i_sep(1.0f)
        .max_rate_out(2.0f).d_filter_Tf(0.125f).conditional_integration(true);
}

void test_fault_preserves_state_and_history() {
    const ctl::PIDConfig cfg = stateful_config();
    ctl::PID interrupted(cfg);
    ctl::PID uninterrupted(cfg);
    for (const Input &input : sequence) {
        CHECK(interrupted.calc(input.cmd, input.measure, input.dt)
            == uninterrupted.calc(input.cmd, input.measure, input.dt));
    }

    const float invalid[] = {
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(),
        -std::numeric_limits<float>::infinity(),
    };
    for (float value : invalid) {
        for (int field = 0; field < 4; ++field) {
            const ctl::PIDState before = interrupted.get_state();
            const ctl::PIDStatus status_before = interrupted.status();
            ctl::PIDPorts ports;
            ports.meas_dot_ = &value;
            const float output = interrupted.calc(
                field == 0 ? value : 1.0f,
                field == 1 ? value : 0.25f,
                field == 2 ? value : 0.125f,
                field == 3 ? &ports : nullptr);

            // A rejected tick is an identity operation on control state.
            CHECK(output == before.output_);
            CHECK(same_state(interrupted.get_state(), before));
            CHECK(same_status(interrupted.status(), status_before));
            CHECK(interrupted.input_fault());

            // Recovery also exposes changes to hidden filter/ramp history.
            for (const Input &input : sequence) {
                CHECK(interrupted.calc(input.cmd, input.measure, input.dt)
                    == uninterrupted.calc(input.cmd, input.measure, input.dt));
                CHECK(same_state(interrupted.get_state(), uninterrupted.get_state()));
                CHECK(same_status(interrupted.status(), uninterrupted.status()));
            }
            CHECK(interrupted.input_fault());
            CHECK(!uninterrupted.input_fault());
        }
    }
}

void test_reset_restores_fresh_history() {
    ctl::PIDConfig cfg = stateful_config();
    ctl::PID reused(cfg);
    for (const Input &input : sequence) {
        const float output = reused.calc(input.cmd, input.measure, input.dt);
        CHECK(output == reused.get_state().output_);
    }
    reused.set_integral(0.25f);
    cfg.gains_.kp_ = 3.0f;
    reused.set_gains(cfg.gains_);
    ctl::PIDPorts limits;
    limits.limit_pos_ = true;
    const float blocked = reused.calc(0.25f, 0.0f, 0.125f, &limits);
    CHECK(blocked == reused.get_state().output_);
    CHECK(reused.status().i_blocked_);
    const float held = reused.calc(
        std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.125f);
    CHECK(held == reused.get_state().output_);
    CHECK(reused.input_fault());

    reused.reset();
    ctl::PID fresh(cfg);
    CHECK(same_state(reused.get_state(), fresh.get_state()));
    CHECK(same_status(reused.status(), fresh.status()));
    CHECK(!reused.input_fault());
    for (const Input &input : sequence) {
        CHECK(reused.calc(input.cmd, input.measure, input.dt)
            == fresh.calc(input.cmd, input.measure, input.dt));
        CHECK(same_state(reused.get_state(), fresh.get_state()));
        CHECK(same_status(reused.status(), fresh.status()));
    }
}

void test_history_advances_during_freeze_and_external_derivative() {
    const ctl::PIDConfig cfg = ctl::PIDConfig{}.ki(8.0f).kd(1.0f)
        .limit_i(2.0f).thresh_i_sep(0.5f);
    ctl::PID pid(cfg);
    const float first = pid.calc(5.0f, 2.0f, 0.125f);
    CHECK(first == pid.get_state().output_);
    CHECK(pid.status().i_frozen_);

    const float second = pid.calc(2.0f, 2.0f, 0.125f);
    CHECK(second == pid.get_state().output_);
    CHECK(!pid.status().i_frozen_);
    // A positive previous error contributes after separation ends.
    CHECK(pid.get_state().integral_ > 0.0f);
    // An unchanged measurement has zero derivative when Tf is zero.
    CHECK(pid.get_state().d_term_ == 0.0f);

    float derivative = -2.0f;
    ctl::PIDPorts ports;
    ports.meas_dot_ = &derivative;
    const float external = pid.calc(3.0f, 3.0f, 0.125f, &ports);
    CHECK(external == pid.get_state().output_);
    const float internal = pid.calc(3.0f, 3.0f, 0.125f);
    CHECK(internal == pid.get_state().output_);
    CHECK(pid.get_state().d_term_ == 0.0f);
}

void test_status_refreshes_each_tick() {
    const ctl::PIDConfig cfg = ctl::PIDConfig{}.kp(8.0f).ki(16.0f)
        .limit_out(1.0f).limit_i(0.25f).thresh_i_sep(1.0f)
        .max_rate_out(0.25f);
    ctl::PID pid(cfg);
    const float saturated = pid.calc(0.5f, 0.0f, 0.125f);
    CHECK(saturated == pid.get_state().output_);
    CHECK(pid.status().out_saturated_ && pid.status().i_saturated_);
    CHECK(!pid.status().i_frozen_ && !pid.status().dt_rejected_);

    const float frozen = pid.calc(2.0f, 0.0f, 0.0f);
    CHECK(frozen == pid.get_state().output_);
    CHECK(pid.status().out_saturated_ && !pid.status().i_saturated_);
    CHECK(pid.status().i_frozen_ && pid.status().dt_rejected_);

    for (int tick = 0; tick < 2; ++tick) {
        const float output = pid.calc(0.0f, 0.0f, 0.125f);
        CHECK(output == pid.get_state().output_);
    }
    CHECK(!pid.status().out_saturated_ && !pid.status().i_saturated_);
    CHECK(!pid.status().i_frozen_ && !pid.status().dt_rejected_);
}

void test_conditional_flag_lifecycle() {
    ctl::PID pid(ctl::PIDConfig{}.ki(2.0f).conditional_integration(true));
    ctl::PIDPorts ports;
    ports.limit_pos_ = true;
    const float blocked = pid.calc(1.0f, 0.0f, 0.125f, &ports);
    CHECK(blocked == pid.get_state().output_);
    CHECK(pid.status().i_blocked_);
    const ctl::PIDState before = pid.get_state();
    const ctl::PIDStatus status_before = pid.status();
    const float held = pid.calc(std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.125f);
    CHECK(held == before.output_);
    CHECK(same_state(pid.get_state(), before));
    CHECK(same_status(pid.status(), status_before));

    const float resumed = pid.calc(1.0f, 0.0f, 0.125f);
    CHECK(resumed == pid.get_state().output_);
    CHECK(!pid.status().i_blocked_);
    CHECK(pid.input_fault());
    pid.reset();
    CHECK(!pid.status().i_blocked_ && !pid.input_fault());
}

}  // namespace

int main() {
    test_fault_preserves_state_and_history();
    test_reset_restores_fresh_history();
    test_history_advances_during_freeze_and_external_derivative();
    test_status_refreshes_each_tick();
    test_conditional_flag_lifecycle();
    std::printf("PID state properties: %d failure(s)\n", failures);
    return failures ? 1 : 0;
}
