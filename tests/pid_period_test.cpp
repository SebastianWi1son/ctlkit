#include "pid/solver/pid_solver.hpp"
#include "pid/solver/check/period.hpp"

#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <limits>
#include <type_traits>

using namespace ctl::pid;
static_assert(std::is_aggregate_v<Config>);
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

void check_invalid(const PeriodPolicy &policy) {
    CHECK(check::validate_period_policy(policy) == Error::invalid_configuration);
    PID controller(Config{}, policy);
    CHECK(controller.configuration_error() == Error::invalid_configuration);
    CHECK(controller.input_fault());
    const auto result = controller.solve(0.5f, 0.25f, 0.125f);
    CHECK(result.error_ == Error::invalid_configuration);
    controller.reset();
    CHECK(controller.input_fault());
}

void test_policy() {
    // Fixed defaults are specified in docs/public/spec/pid.md; they are not
    // estimated numerical outputs. Interval probes use prescribed endpoints.
    const PeriodPolicy base;
    CHECK(base.dt_min_ == 1e-9f && base.dt_max_ == 0.5f);
    CHECK(base.dt_fallback_ == 0.001f && base.action_ == PeriodAction::substitute);
    CHECK(PeriodPolicy::dt_min_supported == 1e-9f && PeriodPolicy::dt_max_supported == 0.5f);
    CHECK(check::validate_period_policy(base) == Error::none);
    auto bad = base;
    bad.dt_min_ = std::nextafter(1e-9f, 0.0f);
    check_invalid(bad);
    bad = base;
    bad.dt_max_ = std::nextafter(0.5f, 1.0f);
    check_invalid(bad);
    bad = base;
    bad.dt_min_ = 0.25f;
    bad.dt_max_ = 0.125f;
    check_invalid(bad);
    bad = base;
    bad.dt_fallback_ = std::nextafter(1e-9f, 0.0f);
    check_invalid(bad);
    bad = base;
    bad.dt_fallback_ = std::nextafter(0.5f, 1.0f);
    check_invalid(bad);
    bad = base;
    bad.action_ = static_cast<PeriodAction>(-1);
    check_invalid(bad);
    for (float invalid : {std::numeric_limits<float>::quiet_NaN(),
                          std::numeric_limits<float>::infinity(),
                          -std::numeric_limits<float>::infinity()}) {
        for (auto field : {&PeriodPolicy::dt_min_, &PeriodPolicy::dt_max_, &PeriodPolicy::dt_fallback_}) {
            bad = base;
            bad.*field = invalid;
            check_invalid(bad);
        }
    }
    // Inclusive boundaries and zero-width ranges follow ordered interval membership.
    const PeriodPolicy single{0.125f, 0.125f, 0.125f, PeriodAction::reject};
    CHECK(check::validate_period_policy(single) == Error::none);
    CHECK(check::resolve_period(single.dt_min_, single).error_ == Error::none);
    CHECK(check::resolve_period(std::nextafter(single.dt_min_, 0.0f), single).error_ == Error::invalid_dt);
    CHECK(check::resolve_period(std::nextafter(single.dt_max_, 1.0f), single).error_ == Error::invalid_dt);
}

void test_resolution() {
    for (auto action : {PeriodAction::substitute, PeriodAction::reject}) {
        const PeriodPolicy policy{0.0625f, 0.25f, 0.125f, action};
        for (float dt : {policy.dt_min_, policy.dt_max_, policy.dt_fallback_}) {
            const auto decision = check::resolve_period(dt, policy);
            CHECK(decision.error_ == Error::none && decision.dt_ == dt && !decision.substituted_);
        }
        for (float dt : {0.0f, -1.0f, 1.0f,
                         std::nextafter(policy.dt_min_, 0.0f), std::nextafter(policy.dt_max_, 1.0f)}) {
            const auto decision = check::resolve_period(dt, policy);
            if (action == PeriodAction::reject) {
                CHECK(decision.error_ == Error::invalid_dt && std::isnan(decision.dt_) && !decision.substituted_);
            } else {
                CHECK(decision.error_ == Error::none && decision.dt_ == policy.dt_fallback_ && decision.substituted_);
            }
        }
        for (float dt : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(),
                         -std::numeric_limits<float>::infinity()}) {
            CHECK(check::resolve_period(dt, policy).error_ == Error::invalid_dt);
        }
    }
}

void test_default_compatibility() {
    const Config configuration = Config{}.kp(1.0f).ki(2.0f).kd(0.5f)
        .d_filter_Tf(0.125f).max_rate_out(2.0f);
    // The old constructor, explicit default policy, and explicit effective dt
    // must agree. This is an exact equivalence property; golden CSVs separately
    // validate the algorithm's numerical values.
    for (float dt : {0.0f, -1.0f, 1.0f, std::numeric_limits<float>::denorm_min(),
                     1e-9f, 0.5f, 0.125f}) {
        PID legacy(configuration), explicit_policy(configuration, PeriodPolicy{}), reference(configuration);
        const bool substituted = dt < 1e-9f || dt > 0.5f;
        const auto actual = legacy.solve(0.5f, 0.25f, dt);
        const auto explicit_result = explicit_policy.solve(0.5f, 0.25f, dt);
        const auto equivalent = reference.solve(0.5f, 0.25f, substituted ? 0.001f : dt);
        CHECK(actual.error_ == Error::none && explicit_result.error_ == Error::none && equivalent.error_ == Error::none);
        CHECK(actual.value_ == explicit_result.value_ && actual.value_ == equivalent.value_);
        CHECK(same_state(legacy.get_state(), explicit_policy.get_state()));
        CHECK(same_state(legacy.get_state(), reference.get_state()));
        CHECK(same_status(legacy.status(), explicit_policy.status()));
        CHECK(legacy.status().dt_rejected_ == substituted && !reference.status().dt_rejected_);
        CHECK(!legacy.input_fault());
    }
}

void test_controller() {
    const Config configuration = Config{}.kp(1.0f).ki(2.0f).kd(0.5f)
        .d_filter_Tf(0.125f).max_rate_out(2.0f);
    for (auto action : {PeriodAction::substitute, PeriodAction::reject}) {
        const PeriodPolicy policy{0.0625f, 0.25f, 0.125f, action};
        PID controller(configuration, policy);
        CHECK(controller.solve(1.0f, 0.25f, 0.125f).error_ == Error::none);
        PID reference = controller;
        const State state = controller.get_state();
        const Status status = controller.status();
        const auto actual = controller.solve(0.5f, 0.125f, 0.5f);
        if (action == PeriodAction::reject) {
            CHECK(actual.error_ == Error::invalid_dt && actual.value_ == state.output_);
            CHECK(same_state(controller.get_state(), state) && same_status(controller.status(), status));
            CHECK(controller.input_fault());
        } else {
            // Identical accepted inputs/histories must give identical trajectories.
            // The reference is an equivalence property, not a numerical oracle.
            const auto expected = reference.solve(0.5f, 0.125f, policy.dt_fallback_);
            CHECK(actual.error_ == Error::none && actual.value_ == expected.value_);
            CHECK(same_state(controller.get_state(), reference.get_state()));
            CHECK(controller.status().dt_rejected_ && !controller.input_fault());
        }
        const auto continued = controller.solve(-0.5f, 0.25f, 0.125f);
        const auto expected = reference.solve(-0.5f, 0.25f, 0.125f);
        CHECK(continued.error_ == Error::none && continued.value_ == expected.value_);
        CHECK(same_state(controller.get_state(), reference.get_state()));
        CHECK(!controller.status().dt_rejected_);
    }
    // Preserve input classification priority: nonfinite dt before reading ports;
    // finite range rejection after validating their values.
    PID rejected(configuration, PeriodPolicy{0.0625f, 0.25f, 0.125f, PeriodAction::reject});
    Ports ports;
    ports.feedforward_ = std::numeric_limits<float>::quiet_NaN();
    CHECK(rejected.solve(0.5f, 0.125f, 0.5f, &ports).error_ == Error::invalid_input);
    CHECK(rejected.solve(0.5f, 0.125f, std::numeric_limits<float>::infinity(), &ports).error_ == Error::invalid_dt);
    // Rejection preserves a previous substitution flag as part of the last accepted tick.
    PID substituted(configuration, PeriodPolicy{0.0625f, 0.25f, 0.125f, PeriodAction::substitute});
    CHECK(substituted.solve(0.5f, 0.125f, 0.5f).error_ == Error::none);
    const Status before = substituted.status();
    CHECK(before.dt_rejected_);
    CHECK(substituted.solve(0.5f, 0.125f, std::numeric_limits<float>::infinity()).error_ == Error::invalid_dt);
    CHECK(same_status(before, substituted.status()));
}

void test_policy_lifecycle() {
    const PeriodPolicy policy{0.0625f, 0.25f, 0.125f, PeriodAction::reject};
    const Config configuration = Config{}.kp(2.0f).ki(4.0f).kd(0.5f)
        .d_filter_Tf(0.125f).out_range(0.5f).thresh_i_sep(0.25f);
    for (float dt : {0.0f, -1.0f, 0.5f, std::numeric_limits<float>::infinity(),
                     std::numeric_limits<float>::quiet_NaN()}) {
        PID controller(configuration, policy);
        CHECK(controller.solve(1.0f, 0.25f, 0.125f).error_ == Error::none);
        CHECK(controller.status().i_frozen_);
        const State before = controller.get_state();
        const Status flags = controller.status();
        PID reference = controller;
        CHECK(controller.solve(0.25f, 0.125f, dt).error_ == Error::invalid_dt);
        CHECK(same_state(controller.get_state(), before) && same_status(controller.status(), flags));
        CHECK(controller.input_fault());
        const auto continued = controller.solve(0.25f, 0.125f, 0.125f);
        const auto equivalent = reference.solve(0.25f, 0.125f, 0.125f);
        CHECK(continued.error_ == Error::none && continued.value_ == equivalent.value_);
        CHECK(same_state(controller.get_state(), reference.get_state()));
        CHECK(same_status(controller.status(), reference.status()));
        CHECK(controller.initialize(InitialState{}));
        CHECK(controller.input_fault());
        CHECK(controller.solve(0.25f, 0.125f, 0.5f).error_ == Error::invalid_dt);
        controller.reset();
        CHECK(!controller.input_fault());
        CHECK(controller.solve(0.25f, 0.125f, 0.5f).error_ == Error::invalid_dt);
    }
    // Even unused fallback values must be valid under the complete policy.
    const PeriodPolicy invalid{0.0625f, 0.25f, 0.5f, PeriodAction::reject};
    PID rejected(configuration, invalid);
    const State state = rejected.get_state();
    CHECK(!rejected.initialize(InitialState{}));
    rejected.set_integral(0.25f);
    CHECK(same_state(state, rejected.get_state()));
    rejected.set_gains(Gains{1.0f, 0.0f, 0.0f});
    CHECK(rejected.configuration_error() == Error::invalid_configuration);

    // max(binary32)*2 overflows before clamping. A substituted dt must not
    // update flags or any history when a later mathematical stage fails.
    const float largest = std::numeric_limits<float>::max();
    PID overflow(Config{}.kp(largest), PeriodPolicy{0.0625f, 0.25f, 0.125f, PeriodAction::substitute});
    CHECK(overflow.initialize(InitialState{0.0f, 0.0f, 0.0f, 0.0f, 0.25f}));
    const State before = overflow.get_state();
    const Status flags = overflow.status();
    const auto failure = overflow.solve(2.0f, 0.0f, 0.5f);
    CHECK(failure.error_ == Error::numerical_failure && failure.value_ == before.output_);
    CHECK(same_state(overflow.get_state(), before) && same_status(overflow.status(), flags));
}

int main() {
    test_policy();
    test_resolution();
    test_controller();
    test_default_compatibility();
    test_policy_lifecycle();
    std::printf("PID period policy: %d failures\n", failures);
    return failures ? 1 : 0;
}
