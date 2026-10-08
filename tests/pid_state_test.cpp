#include <pid/solver/pid_solver.hpp>

#include <cstdio>
#include <initializer_list>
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
bool same_state(const ctl::pid::State &a, const ctl::pid::State &b) {
    return a.error_ == b.error_ && a.p_term_ == b.p_term_
        && a.d_term_ == b.d_term_ && a.integral_ == b.integral_
        && a.output_ == b.output_ && a.ff_term_ == b.ff_term_;
}

bool same_status(const ctl::pid::Status &a, const ctl::pid::Status &b) {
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

ctl::pid::Config stateful_config() {
    return ctl::pid::Config{}.kp(2.0f).ki(4.0f).kd(0.5f)
        .out_range(1.0f).i_range(0.5f).thresh_i_sep(1.0f)
        .max_rate_out(2.0f).d_filter_Tf(0.125f).conditional_integration(true);
}

void test_fault_preserves_state_and_history() {
    const ctl::pid::Config cfg = stateful_config();
    ctl::pid::PID interrupted(cfg);
    ctl::pid::PID uninterrupted(cfg);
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
            const ctl::pid::State before = interrupted.get_state();
            const ctl::pid::Status status_before = interrupted.status();
            ctl::pid::Ports ports;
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
    ctl::pid::Config cfg = stateful_config();
    ctl::pid::PID reused(cfg);
    for (const Input &input : sequence) {
        const float output = reused.calc(input.cmd, input.measure, input.dt);
        CHECK(output == reused.get_state().output_);
    }
    reused.set_integral(0.25f);
    cfg.gains_.kp_ = 3.0f;
    reused.set_gains(cfg.gains_);
    ctl::pid::Ports limits;
    limits.limit_pos_ = true;
    const float blocked = reused.calc(0.25f, 0.0f, 0.125f, &limits);
    CHECK(blocked == reused.get_state().output_);
    CHECK(reused.status().i_blocked_);
    const float held = reused.calc(
        std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.125f);
    CHECK(held == reused.get_state().output_);
    CHECK(reused.input_fault());

    reused.reset();
    ctl::pid::PID fresh(cfg);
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
    const ctl::pid::Config cfg = ctl::pid::Config{}.ki(8.0f).kd(1.0f)
        .i_range(2.0f).thresh_i_sep(0.5f);
    ctl::pid::PID pid(cfg);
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
    ctl::pid::Ports ports;
    ports.meas_dot_ = &derivative;
    const float external = pid.calc(3.0f, 3.0f, 0.125f, &ports);
    CHECK(external == pid.get_state().output_);
    const float internal = pid.calc(3.0f, 3.0f, 0.125f);
    CHECK(internal == pid.get_state().output_);
    CHECK(pid.get_state().d_term_ == 0.0f);
}

void test_status_refreshes_each_tick() {
    const ctl::pid::Config cfg = ctl::pid::Config{}.kp(8.0f).ki(16.0f)
        .out_range(1.0f).i_range(0.25f).thresh_i_sep(1.0f)
        .max_rate_out(0.25f);
    ctl::pid::PID pid(cfg);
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
    ctl::pid::PID pid(ctl::pid::Config{}.ki(2.0f).conditional_integration(true));
    ctl::pid::Ports ports;
    ports.limit_pos_ = true;
    const float blocked = pid.calc(1.0f, 0.0f, 0.125f, &ports);
    CHECK(blocked == pid.get_state().output_);
    CHECK(pid.status().i_blocked_);
    const ctl::pid::State before = pid.get_state();
    const ctl::pid::Status status_before = pid.status();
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

ctl::pid::InitialState initial_seed() {
    ctl::pid::InitialState seed;
    seed.error_prev_ = 0.25f;
    seed.measure_prev_ = 0.5f;
    seed.integral_ = 0.125f;
    seed.d_filter_output_ = 0.125f;
    seed.output_ = 0.5f;
    return seed;
}

void check_rejected_initialization(ctl::pid::PID &pid, const ctl::pid::InitialState &seed) {
    ctl::pid::PID uninterrupted = pid;
    CHECK(!pid.initialize(seed));
    CHECK(pid.input_fault());
    CHECK(same_state(pid.get_state(), uninterrupted.get_state()));
    CHECK(same_status(pid.status(), uninterrupted.status()));
    // Equivalent continuation exposes partial writes to hidden history as well.
    for (const Input &input : sequence) {
        CHECK(pid.calc(input.cmd, input.measure, input.dt)
            == uninterrupted.calc(input.cmd, input.measure, input.dt));
        CHECK(same_state(pid.get_state(), uninterrupted.get_state()));
        CHECK(same_status(pid.status(), uninterrupted.status()));
    }
}

void test_initialization_cache_and_lifecycle() {
    const ctl::pid::Config cfg = stateful_config().kp(1.0f);
    ctl::pid::PID reused(cfg), fresh(cfg);
    for (const Input &input : sequence) {
        const float output = reused.calc(input.cmd, input.measure, input.dt);
        CHECK(output == reused.get_state().output_);
    }
    const float held = reused.calc(std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.125f);
    CHECK(held == reused.get_state().output_);
    CHECK(reused.input_fault());

    const ctl::pid::InitialState seed = initial_seed();
    CHECK(reused.initialize(seed));
    CHECK(fresh.initialize(seed));
    const ctl::pid::State &state = reused.get_state();
    CHECK(state.error_ == seed.error_prev_);
    CHECK(state.p_term_ == seed.error_prev_); // kp=1: exact identity.
    CHECK(state.integral_ == seed.integral_);
    CHECK(state.d_term_ == seed.d_filter_output_);
    CHECK(state.output_ == seed.output_);
    CHECK(same_status(reused.status(), ctl::pid::Status()));
    CHECK(reused.input_fault() && !fresh.input_fault());

    const float fallback = reused.calc(std::numeric_limits<float>::infinity(), 0.0f, 0.125f);
    CHECK(fallback == seed.output_);
    CHECK(same_state(reused.get_state(), fresh.get_state()));
    for (const Input &input : sequence) {
        CHECK(reused.calc(input.cmd, input.measure, input.dt)
            == fresh.calc(input.cmd, input.measure, input.dt));
        CHECK(same_state(reused.get_state(), fresh.get_state()));
        CHECK(same_status(reused.status(), fresh.status()));
    }
    reused.reset();
    fresh.reset();
    CHECK(!reused.input_fault());
    CHECK(same_state(reused.get_state(), fresh.get_state()));
    for (const Input &input : sequence) {
        CHECK(reused.calc(input.cmd, input.measure, input.dt)
            == fresh.calc(input.cmd, input.measure, input.dt));
        CHECK(same_state(reused.get_state(), fresh.get_state()));
    }
}

void test_initialization_rejection_preserves_history() {
    ctl::pid::PID pid(stateful_config());
    for (const Input &input : sequence) {
        const float output = pid.calc(input.cmd, input.measure, input.dt);
        CHECK(output == pid.get_state().output_);
    }
    float ctl::pid::InitialState::* fields[] = {
        &ctl::pid::InitialState::error_prev_, &ctl::pid::InitialState::measure_prev_,
        &ctl::pid::InitialState::integral_, &ctl::pid::InitialState::d_filter_output_,
        &ctl::pid::InitialState::output_,
    };
    const float invalid[] = {std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()};
    for (auto field : fields) {
        for (float value : invalid) {
            ctl::pid::InitialState seed = initial_seed();
            seed.*field = value;
            check_rejected_initialization(pid, seed);
        }
    }
    // A positive clamp can mask a missing finite guard for infinity. Exercise
    // disabled limits too, so rejecting non-finite seeds is independently held.
    {
        ctl::pid::PID unlimited(ctl::pid::Config{}.kp(1.0f)
            .i_range(ctl::pid::LimitMode::unlimited).out_range(ctl::pid::LimitMode::unlimited));
        for (auto field : fields) {
            for (float value : invalid) {
                ctl::pid::InitialState seed = initial_seed();
                seed.*field = value;
                check_rejected_initialization(unlimited, seed);
            }
        }
    }
    for (float sign : {-1.0f, 1.0f}) {
        ctl::pid::InitialState seed = initial_seed();
        seed.integral_ = sign * 2.0f;
        check_rejected_initialization(pid, seed);
        seed = initial_seed();
        seed.output_ = sign * 2.0f;
        check_rejected_initialization(pid, seed);
    }
    for (float value : invalid) {
        ctl::pid::PID bad_i(ctl::pid::Config{}.i_range(value));
        ctl::pid::PID bad_out(ctl::pid::Config{}.out_range(value));
        CHECK(!bad_i.initialize(ctl::pid::InitialState()));
        CHECK(!bad_out.initialize(ctl::pid::InitialState()));
        CHECK(bad_i.input_fault() && bad_out.input_fault());
    }
    ctl::pid::PID overflow(ctl::pid::Config{}.kp(std::numeric_limits<float>::max()));
    ctl::pid::InitialState seed;
    seed.error_prev_ = 2.0f;
    CHECK(!overflow.initialize(seed));
    CHECK(overflow.input_fault());
}

void test_initialization_boundaries_and_default() {
    const ctl::pid::Config cfg = stateful_config();
    ctl::pid::PID pid(cfg);
    for (float sign : {-1.0f, 1.0f}) {
        ctl::pid::InitialState seed = initial_seed();
        seed.integral_ = sign * cfg.limits_.i_range_.upper_;
        seed.output_ = sign * cfg.limits_.out_range_.upper_;
        CHECK(pid.initialize(seed));
        CHECK(pid.get_state().integral_ == seed.integral_);
        CHECK(pid.get_state().output_ == seed.output_);
    }
    {
        ctl::pid::PID unlimited(ctl::pid::Config{}
            .i_range(ctl::pid::LimitMode::unlimited).out_range(ctl::pid::LimitMode::unlimited));
        ctl::pid::InitialState seed;
        seed.integral_ = 2.0f;
        seed.output_ = -2.0f;
        CHECK(unlimited.initialize(seed));
        CHECK(unlimited.get_state().integral_ == seed.integral_);
        CHECK(unlimited.get_state().output_ == seed.output_);
    }
    CHECK(pid.initialize(ctl::pid::InitialState()));
    ctl::pid::PID fresh(cfg);
    CHECK(same_state(pid.get_state(), fresh.get_state()));
    CHECK(same_status(pid.status(), fresh.status()));
    CHECK(!pid.input_fault());
    for (const Input &input : sequence) {
        CHECK(pid.calc(input.cmd, input.measure, input.dt)
            == fresh.calc(input.cmd, input.measure, input.dt));
        CHECK(same_state(pid.get_state(), fresh.get_state()));
        CHECK(same_status(pid.status(), fresh.status()));
    }
}

}  // namespace

int main() {
    test_fault_preserves_state_and_history();
    test_reset_restores_fresh_history();
    test_history_advances_during_freeze_and_external_derivative();
    test_status_refreshes_each_tick();
    test_conditional_flag_lifecycle();
    test_initialization_cache_and_lifecycle();
    test_initialization_rejection_preserves_history();
    test_initialization_boundaries_and_default();
    std::printf("PID state properties: %d failure(s)\n", failures);
    return failures ? 1 : 0;
}
