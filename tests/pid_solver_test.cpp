#include <pid/solver/pid_solver.hpp>
#include <pid/core/contracts/step.hpp>

#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <limits>

namespace {
int failures = 0;
#define CHECK(condition) do { if (!(condition)) { \
    std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); ++failures; \
} } while (0)

using namespace ctl::pid;

bool same_state(const State &a, const State &b) {
    return a.error_ == b.error_ && a.p_term_ == b.p_term_ && a.d_term_ == b.d_term_
        && a.integral_ == b.integral_ && a.output_ == b.output_ && a.ff_term_ == b.ff_term_;
}

bool same_status(const Status &a, const Status &b) {
    return a.out_saturated_ == b.out_saturated_ && a.i_saturated_ == b.i_saturated_
        && a.i_frozen_ == b.i_frozen_ && a.dt_rejected_ == b.dt_rejected_
        && a.i_blocked_ == b.i_blocked_;
}

void test_input_rejection_and_continuation() {
    const Result unavailable;
    CHECK(std::isnan(unavailable.value_) && unavailable.error_ == Error::numerical_failure);
    const float invalid[] = {std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()};
    const Config configuration = Config{}.kp(1.0f).ki(2.0f).kd(0.5f)
        .d_filter_Tf(0.125f).conditional_integration(true);
    for (float value : invalid) {
        for (int field = 0; field != 5; ++field) {
            PID controller(configuration);
            const auto first = controller.solve(1.0f, 0.25f, 0.125f);
            CHECK(first.error_ == Error::none);
            PID reference = controller;
            const State state = controller.get_state();
            const Status status = controller.status();
            float derivative = 0.5f;
            Ports ports;
            ports.meas_dot_ = &derivative;
            float command = 0.5f, measure = 0.25f, dt = 0.125f;
            if (field == 0) { command = value; }
            if (field == 1) { measure = value; }
            if (field == 2) { dt = value; }
            if (field == 3) { derivative = value; }
            if (field == 4) { ports.feedforward_ = value; }
            const auto rejected = controller.solve(command, measure, dt, &ports);
            CHECK(rejected.error_ == (field == 2 ? Error::invalid_dt : Error::invalid_input));
            CHECK(rejected.value_ == state.output_);
            CHECK(same_state(controller.get_state(), state));
            CHECK(same_status(controller.status(), status));
            CHECK(controller.input_fault());
            // Omission of the rejected tick must preserve the entire trajectory.
            // Prescribed inputs and equal accepted histories give exact equality.
            for (const auto &input : {StepInput{0.5f, 0.25f, 0.125f},
                                      StepInput{-0.25f, 0.125f, 0.125f}}) {
                const auto continued = controller.solve(input.command_, input.measure_, input.dt_);
                const auto expected = reference.solve(input.command_, input.measure_, input.dt_);
                CHECK(continued.error_ == Error::none && expected.error_ == Error::none);
                CHECK(continued.value_ == expected.value_);
                CHECK(same_state(controller.get_state(), reference.get_state()));
                CHECK(same_status(controller.status(), reference.status()));
                CHECK(controller.input_fault() && !reference.input_fault());
            }
            controller.reset();
            CHECK(!controller.input_fault());
        }
    }
}

void test_configuration_repair() {
    PID controller(Config{}.kp(std::numeric_limits<float>::quiet_NaN()));
    CHECK(controller.configuration_error() == Error::invalid_configuration);
    const auto rejected = controller.solve(1.0f, 0.0f, 0.125f);
    CHECK(rejected.error_ == Error::invalid_configuration);
    CHECK(rejected.value_ == controller.get_state().output_);
    controller.set_gains(Gains{1.0f, 0.0f, 0.0f});
    CHECK(controller.configuration_error() == Error::none);
    const auto accepted = controller.solve(1.0f, 0.0f, 0.125f);
    CHECK(accepted.error_ == Error::none);
    CHECK(accepted.value_ == 1.0f); // P=1*1; I=D=FF=0, no limits.
    CHECK(controller.input_fault());
    controller.reset();
    CHECK(!controller.input_fault());
}

void test_period_policy_fault_survives_gain_change() {
    // dt_min_ > dt_max_ violates the documented policy range, independent of the gains.
    const PeriodPolicy inverted{0.25f, 0.125f, 0.125f, PeriodAction::reject};
    PID controller(Config{}.kp(1.0f), inverted);
    CHECK(controller.configuration_error() == Error::invalid_configuration);
    controller.set_gains(Gains{2.0f, 0.0f, 0.0f});
    CHECK(controller.configuration_error() == Error::invalid_configuration);
    CHECK(controller.solve(1.0f, 0.0f, 0.125f).error_ == Error::invalid_configuration);
}

void test_restore_repairs_configuration() {
    // The snapshot source shares limits, tunings and period policy; only the target's gains are invalid.
    const Config valid = Config{}.kp(1.0f);
    PID source(valid);
    CHECK(source.solve(0.5f, 0.0f, 0.125f).error_ == Error::none);
    PID target(Config{}.kp(std::numeric_limits<float>::quiet_NaN()));
    CHECK(target.configuration_error() == Error::invalid_configuration);
    CHECK(target.restore(source.snapshot()));
    CHECK(target.configuration_error() == Error::none);
    const auto restored = target.solve(1.0f, 0.0f, 0.125f);
    const auto expected = source.solve(1.0f, 0.0f, 0.125f);
    CHECK(restored.error_ == Error::none && expected.error_ == Error::none);
    CHECK(restored.value_ == expected.value_);
    CHECK(restored.value_ == 1.0f); // P=1*1; I=D=FF=0, no limits.
}

void test_numerical_rejection() {
    PID controller(Config{}.kp(std::numeric_limits<float>::max()).out_range(1.0f));
    const InitialState seed{0.0f, 0.0f, 0.0f, 0.0f, 0.25f};
    CHECK(controller.initialize(seed));
    const State state = controller.get_state();
    const Status status = controller.status();
    // max(binary32)*2 exceeds its representable range before output clamping.
    const auto result = controller.solve(2.0f, 0.0f, 0.125f);
    CHECK(result.error_ == Error::numerical_failure);
    CHECK(result.value_ == seed.output_);
    CHECK(same_state(controller.get_state(), state));
    CHECK(same_status(controller.status(), status));
    CHECK(controller.input_fault());
}

void test_effective_dt() {
    const Config configuration = Config{}.ki(2.0f).kd(0.5f).d_filter_Tf(0.125f);
    for (float dt : {0.0f, -1.0f, 1.0f, std::numeric_limits<float>::denorm_min()}) {
        PID controller(configuration), reference(configuration);
        const auto actual = controller.solve(0.5f, 0.25f, dt);
        const auto expected = reference.solve(0.5f, 0.25f, 0.001f);
        CHECK(actual.error_ == Error::none && expected.error_ == Error::none);
        CHECK(actual.value_ == expected.value_);
        CHECK(same_state(controller.get_state(), reference.get_state()));
        CHECK(controller.status().dt_rejected_ && !reference.status().dt_rejected_);
        CHECK(!controller.input_fault());
        CHECK(controller.solve(0.25f, 0.125f, 0.125f).error_ == Error::none);
        CHECK(!controller.status().dt_rejected_);
    }
}
}

int main() {
    test_input_rejection_and_continuation();
    test_configuration_repair();
    test_restore_repairs_configuration();
    test_period_policy_fault_survives_gain_change();
    test_numerical_rejection();
    test_effective_dt();
    std::printf("PID solver: %d failures\n", failures);
    return failures ? 1 : 0;
}
