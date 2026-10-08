#include <pid/solver/pid_solver.hpp>

#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <limits>

namespace {
int failures = 0;
#define CHECK(condition) do { if (!(condition)) { \
    std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); ++failures; \
} } while (0)

constexpr float largest = std::numeric_limits<float>::max();
const float invalid[] = {std::numeric_limits<float>::quiet_NaN(),
    std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()};

bool same_state(const ctl::pid::State &a, const ctl::pid::State &b) {
    return a.error_ == b.error_ && a.p_term_ == b.p_term_
        && a.integral_ == b.integral_ && a.d_term_ == b.d_term_ && a.output_ == b.output_
        && a.ff_term_ == b.ff_term_;
}
bool same_status(const ctl::pid::Status &a, const ctl::pid::Status &b) {
    return a.out_saturated_ == b.out_saturated_ && a.i_saturated_ == b.i_saturated_
        && a.i_frozen_ == b.i_frozen_ && a.dt_rejected_ == b.dt_rejected_
        && a.i_blocked_ == b.i_blocked_;
}
void check_unchanged(const ctl::pid::PID &pid, const ctl::pid::PID &before) {
    CHECK(same_state(pid.get_state(), before.get_state()));
    CHECK(same_status(pid.status(), before.status()));
    CHECK(pid.input_fault());
}
void check_continuation(ctl::pid::PID &pid, ctl::pid::PID &control) {
    // Fixed inputs, identical accepted histories: exact equality, no tolerance.
    const float inputs[][2] = {{0.5f, 0.25f}, {-0.25f, 0.125f}};
    for (const auto &input : inputs) {
        CHECK(pid.calc(input[0], input[1], 0.125f)
            == control.calc(input[0], input[1], 0.125f));
        CHECK(same_state(pid.get_state(), control.get_state()));
        CHECK(same_status(pid.status(), control.status()));
        CHECK(!control.input_fault());
    }
}

void test_configuration() {
    using ctl::pid::Config;
    using Setter = Config &(Config::*)(float);
    const Setter fields[] = {&Config::kp, &Config::ki, &Config::kd,
        static_cast<Setter>(&Config::out_range), static_cast<Setter>(&Config::i_range), &Config::thresh_i_sep,
        &Config::max_rate_out, &Config::d_filter_Tf};
    for (Setter field : fields) {
        for (float value : invalid) {
            Config cfg;
            (cfg.*field)(value);
            ctl::pid::PID pid(cfg);
            CHECK(pid.input_fault());
            ctl::pid::PID before = pid;
            CHECK(pid.calc(1.0f, 0.0f, 0.125f) == 0.0f); // No accepted tick yet.
            check_unchanged(pid, before);
            CHECK(!pid.initialize(ctl::pid::InitialState{}));
            check_unchanged(pid, before);
            pid.set_integral(1.0f);
            check_unchanged(pid, before);
            pid.reset();
            CHECK(pid.input_fault());
            CHECK(pid.calc(1.0f, 0.0f, 0.125f) == 0.0f);
        }
    }
    // Negative Tf is outside the physical filter domain, including tiny values.
    for (float tf : {-0.125f, -std::numeric_limits<float>::denorm_min()}) {
        ctl::pid::PID pid(Config{}.d_filter_Tf(tf));
        CHECK(pid.input_fault());
        CHECK(!pid.initialize(ctl::pid::InitialState{}));
        CHECK(pid.calc(1.0f, 0.0f, 0.125f) == 0.0f);
        pid.reset();
        CHECK(pid.input_fault());
    }
    // Existing finite negative gains/disabled limits and tunings remain valid.
    ctl::pid::PID negative(Config{}.kp(-1.0f).ki(-1.0f).kd(-1.0f)
        .out_range(ctl::pid::LimitMode::unlimited).i_range(ctl::pid::LimitMode::unlimited).thresh_i_sep(-1.0f).max_rate_out(-1.0f));
    CHECK(!negative.input_fault());
    CHECK(std::isfinite(negative.calc(0.5f, 0.25f, 0.125f)));
    CHECK(!negative.input_fault());

    // Only bad gains can be repaired in place; immutable bad tunings cannot.
    ctl::pid::PID repaired(Config{}.kp(invalid[0]));
    repaired.set_integral(1.0f); // Bad configuration must reject even finite injection.
    repaired.set_gains(ctl::pid::Gains{1.0f, 0.0f, 0.0f});
    CHECK(repaired.input_fault());
    CHECK(repaired.calc(1.0f, 0.0f, 0.125f) == 1.0f); // P=1*1, I=D=0.
    repaired.reset();
    CHECK(!repaired.input_fault());
}

void test_injection() {
    for (float limit : {0.0f, -1.0f, 0.5f}) {
        for (float value : invalid) {
            ctl::pid::Config cfg = ctl::pid::Config{}.kp(1.0f).ki(2.0f).kd(0.5f)
                .d_filter_Tf(0.125f).max_rate_out(1.0f);
            if (limit > 0.0f) { cfg.i_range(limit); }
            else { cfg.i_range(ctl::pid::LimitMode::unlimited); }
            ctl::pid::PID pid(cfg);
            (void)pid.calc(1.0f, 0.25f, 0.125f);
            ctl::pid::PID before = pid;
            pid.set_integral(value);
            check_unchanged(pid, before);
            check_continuation(pid, before);
        }
    }
    using ctl::pid::Gains;
    float Gains::* fields[] = {&Gains::kp_, &Gains::ki_, &Gains::kd_};
    for (auto field : fields) {
        for (float value : invalid) {
            ctl::pid::PID pid(ctl::pid::Config{}.kp(1.0f).ki(2.0f).kd(0.5f)
                .d_filter_Tf(0.125f).max_rate_out(1.0f));
            (void)pid.calc(1.0f, 0.25f, 0.125f);
            ctl::pid::PID before = pid;
            Gains gains{4.0f, 8.0f, 2.0f}; // All differ: exposes partial group writes.
            gains.*field = value;
            pid.set_gains(gains);
            check_unchanged(pid, before);
            check_continuation(pid, before);
        }
    }
    ctl::pid::PID clamp(ctl::pid::Config{}.i_range(0.5f));
    clamp.set_integral(largest);
    CHECK(clamp.calc(0.0f, 0.0f, 0.125f) == 0.5f); // I clamped, P=D=0.
    CHECK(!clamp.input_fault());
}

void test_limit_ranges() {
    using ctl::pid::Config;
    using ctl::pid::PID;
    using ctl::pid::InitialState;
    using ctl::pid::LimitMode;
    // Builder values are literal configuration identity, not numerical predictions.
    Config cfg;
    CHECK(!cfg.limits_.out_range_.enabled_ && !cfg.limits_.i_range_.enabled_);
    CHECK(&cfg.out_range(4) == &cfg && &cfg.i_range(2) == &cfg);
    CHECK(cfg.limits_.out_range_.lower_ == -4 && cfg.limits_.out_range_.upper_ == 4);
    CHECK(cfg.limits_.i_range_.lower_ == -2 && cfg.limits_.i_range_.upper_ == 2);
    CHECK(&cfg.out_range(-2, 4) == &cfg && &cfg.i_range(-0.5f, 1) == &cfg);
    CHECK(cfg.limits_.out_range_.enabled_ && cfg.limits_.out_range_.lower_ == -2
          && cfg.limits_.out_range_.upper_ == 4);
    CHECK(cfg.limits_.i_range_.enabled_ && cfg.limits_.i_range_.lower_ == -0.5f
          && cfg.limits_.i_range_.upper_ == 1);
    CHECK(&cfg.out_range(LimitMode::zero) == &cfg && &cfg.i_range(LimitMode::zero) == &cfg);
    CHECK(cfg.limits_.out_range_.enabled_ && cfg.limits_.out_range_.lower_ == 0
          && cfg.limits_.out_range_.upper_ == 0);
    CHECK(cfg.limits_.i_range_.enabled_ && cfg.limits_.i_range_.lower_ == 0
          && cfg.limits_.i_range_.upper_ == 0);
    cfg.out_range(-2, 4).i_range(-0.5f, 1);
    CHECK(&cfg.out_range(LimitMode::unlimited) == &cfg && &cfg.i_range(LimitMode::unlimited) == &cfg);
    CHECK(!cfg.limits_.out_range_.enabled_ && cfg.limits_.out_range_.lower_ == 0
          && cfg.limits_.out_range_.upper_ == 0);
    CHECK(!cfg.limits_.i_range_.enabled_ && cfg.limits_.i_range_.lower_ == 0
          && cfg.limits_.i_range_.upper_ == 0);

    // Equivalent configurations must have identical accepted histories.
    const Config base = Config{}.kp(1).ki(2).kd(0.25f).d_filter_Tf(0.125f)
        .max_rate_out(1).conditional_integration(true);
    const Config equivalent[][2] = {
        {Config(base).out_range(2).i_range(1), Config(base).out_range(-2, 2).i_range(-1, 1)},
        {Config(base).out_range(0).i_range(0),
         Config(base).out_range(LimitMode::zero).i_range(LimitMode::zero)},
        {Config(base).out_range(0, 0).i_range(0, 0),
         Config(base).out_range(LimitMode::zero).i_range(LimitMode::zero)},
        {Config(base).out_range(2).out_range(LimitMode::unlimited)
                     .i_range(1).i_range(LimitMode::unlimited), base},
        {Config(base).out_range(LimitMode::zero).out_range(-2, 4)
                     .i_range(LimitMode::zero).i_range(-0.5f, 1),
         Config(base).out_range(-2, 4).i_range(-0.5f, 1)},
    };
    for (const auto &pair : equivalent) {
        PID a(pair[0]), b(pair[1]);
        check_continuation(a, b);
        a.reset(); b.reset();
        check_continuation(a, b);
    }
    const Config bad[] = {
        Config{}.out_range(-1), Config{}.i_range(-1),
        Config{}.out_range(2, -1), Config{}.i_range(2, -1),
        Config{}.out_range(1, 2), Config{}.i_range(1, 2),
        Config{}.out_range(-2, -1), Config{}.i_range(-2, -1),
        Config{}.out_range(static_cast<LimitMode>(99)),
        Config{}.i_range(static_cast<LimitMode>(99)),
    };
    auto reject_config = [](const Config &value) {
        PID pid(value), before(pid);
        CHECK(pid.input_fault());
        CHECK(pid.calc(1, 0, 0.125f) == 0); // Defined zero initial state.
        check_unchanged(pid, before);
        CHECK(!pid.initialize(InitialState{}));
        pid.set_integral(1);
        check_unchanged(pid, before);
        pid.reset();
        CHECK(pid.input_fault());
    };
    for (const Config &value : bad) { reject_config(value); }
    for (bool enabled : {false, true}) {
        for (bool output : {false, true}) {
            for (bool upper : {false, true}) {
                for (float value : invalid) {
                    Config value_cfg;
                    auto &range = output ? value_cfg.limits_.out_range_ : value_cfg.limits_.i_range_;
                    range = {enabled, -1, 2};
                    (upper ? range.upper_ : range.lower_) = value;
                    reject_config(value_cfg);
                }
            }
        }
    }

    const Config bounded = Config(base).out_range(-2, 4).i_range(-0.5f, 1);
    PID pid(bounded);
    for (bool upper : {false, true}) {
        InitialState seed{0.25f, 0.5f, upper ? 1.0f : -0.5f, 0.5f, upper ? 4.0f : -2.0f};
        CHECK(pid.initialize(seed));
        CHECK(pid.get_state().integral_ == seed.integral_ && pid.get_state().output_ == seed.output_);
        for (bool output : {false, true}) {
            InitialState bad_seed = seed;
            float &value = output ? bad_seed.output_ : bad_seed.integral_;
            value = std::nextafter(value, upper ? invalid[1] : invalid[2]);
            pid.reset();
            CHECK(pid.initialize(seed));
            PID before(pid);
            CHECK(!pid.initialize(bad_seed));
            check_unchanged(pid, before);
            check_continuation(pid, before);
        }
    }
    // Injection clipping follows the interval endpoint identity, independently of PID arithmetic.
    PID injection(Config{}.i_range(-0.5f, 1));
    injection.set_integral(largest);
    (void)injection.calc(0, 0, 0.125f);
    CHECK(injection.get_state().integral_ == 1 && !injection.input_fault());
    injection.set_integral(-largest);
    (void)injection.calc(0, 0, 0.125f);
    CHECK(injection.get_state().integral_ == -0.5f && !injection.input_fault());
    // Missing injection clamping is otherwise hidden by the next candidate clamp.
    // With |I|=M and |delta|=M, the unclamped candidate is 2M and overflows;
    // an endpoint-sized I plus M rounds to finite M before normal clamping.
    for (float sign : {-1.0f, 1.0f}) {
        PID extreme_injection(Config{}.ki(4).i_range(-0.5f, 1));
        extreme_injection.set_integral(sign * largest);
        (void)extreme_injection.calc(sign * largest, 0, 0.5f);
        CHECK(!extreme_injection.input_fault());
        CHECK(extreme_injection.get_state().integral_ == (sign > 0 ? 1.0f : -0.5f));
    }
    PID reset_control(bounded);
    pid.reset();
    CHECK(same_state(pid.get_state(), reset_control.get_state()));
    CHECK(same_status(pid.status(), reset_control.status()));
    check_continuation(pid, reset_control);
    // Unlimited differs from a finite sentinel at exactly FLT_MAX (CI equality).
    PID unlimited(Config{}.ki(-1).conditional_integration(true));
    InitialState extreme; extreme.integral_ = largest;
    CHECK(unlimited.initialize(extreme));
    (void)unlimited.calc(-1, 0, 0.125f);
    CHECK(!unlimited.status().i_blocked_ && !unlimited.input_fault());
    // Faults cannot be hidden by a zero-width range.
    PID zero(Config{}.kp(largest).out_range(LimitMode::zero));
    CHECK(zero.calc(2, 0, 0.125f) == 0 && zero.input_fault());
}

struct FaultCase {
    const char *name;
    ctl::pid::Config config;
    ctl::pid::InitialState seed;
    float cmd;
    float measure;
    float dt;
    bool external = false;
    float derivative = 0.0f;
};
void test_arithmetic() {
    using ctl::pid::Config;
    using ctl::pid::InitialState;
    // Overflow fixtures follow IEEE binary32 bounds, not measured PID results:
    // FLT_MAX*2 and FLT_MAX+FLT_MAX exceed the largest representable finite value.
    // The same principle covers derivative factor (dt=1/8) and ramp endpoints.
    const FaultCase cases[] = {
        {"error", Config{}.kp(1.0f), {}, largest, -largest, 0.125f},
        {"proportional before clamp", Config{}.kp(largest).out_range(1.0f), {}, 2.0f, 0.0f, 0.125f},
        {"rejected dt then overflow", Config{}.kp(largest), {}, 2.0f, 0.0f, 0.0f},
        {"measurement difference", Config{}.kd(0.125f), InitialState{0.0f, -largest}, largest, largest, 0.125f},
        {"derivative factor with zero difference", Config{}.kd(largest), {}, 0.0f, 0.0f, 0.125f},
        {"internal raw derivative", Config{}.kd(0.25f).out_range(1.0f), {}, 0.0f, largest, 0.125f},
        {"external raw derivative", Config{}.kd(largest).out_range(1.0f), {}, 0.0f, 0.0f, 0.125f, true, 2.0f},
        {"error sum even with zero ki", Config{}, InitialState{largest}, largest, 0.0f, 0.125f},
        {"integral increment before clamp", Config{}.ki(largest).i_range(1.0f), {}, 8.0f, 0.0f, 0.5f},
        {"integral candidate before clamp", Config{}.ki(4.0f).i_range(largest), InitialState{0.0f, 0.0f, largest}, largest, 0.0f, 0.5f},
        {"frozen candidate still checked", Config{}.ki(largest).thresh_i_sep(1.0f), {}, 8.0f, 0.0f, 0.5f},
        {"blocked candidate still checked", Config{}.ki(largest).out_range(1.0f).conditional_integration(true), {}, 8.0f, 0.0f, 0.5f},
        {"P plus D before clamp", Config{}.kp(largest).kd(largest).out_range(1.0f), {}, 1.0f, 0.0f, 0.125f, true, -1.0f},
        {"conditional base", Config{}.kp(1.0f).ki(-4.0f).conditional_integration(true), InitialState{0.0f, 0.0f, largest}, largest, 0.0f, 0.5f},
        {"final request before clamp", Config{}.kp(largest).out_range(1.0f), InitialState{0.0f, 0.0f, largest}, 1.0f, 0.0f, 0.125f},
        {"positive ramp endpoint", Config{}.max_rate_out(largest), InitialState{0.0f, 0.0f, 0.0f, 0.0f, largest}, 0.0f, 0.0f, 0.5f},
        {"negative ramp endpoint", Config{}.max_rate_out(largest), InitialState{0.0f, 0.0f, 0.0f, 0.0f, -largest}, 0.0f, 0.0f, 0.5f},
        // D filter advances locally before the later I/output fault is discovered.
        {"late fault after filtering", Config{}.ki(largest).kd(0.5f).d_filter_Tf(0.125f).max_rate_out(1.0f), {}, 8.0f, 0.25f, 0.5f},
    };
    for (const FaultCase &c : cases) {
        std::printf("arithmetic: %s\n", c.name);
        ctl::pid::PID pid(c.config);
        CHECK(pid.initialize(c.seed));
        ctl::pid::PID before = pid;
        ctl::pid::Ports ports;
        ports.meas_dot_ = c.external ? &c.derivative : nullptr;
        ports.limit_pos_ = true;
        CHECK(pid.calc(c.cmd, c.measure, c.dt, &ports)
            == c.seed.output_);
        // Internal cases must actually use the difference path.
        check_unchanged(pid, before);
        // Replace large gains on both histories, preserving the filter/ramp state.
        pid.set_gains(ctl::pid::Gains{1.0f, 0.0f, 0.0f});
        before.set_gains(ctl::pid::Gains{1.0f, 0.0f, 0.0f});
        if (c.config.tunings_.max_rate_out_ != largest) {
            check_continuation(pid, before);
        }
        CHECK(pid.input_fault());
        pid.reset();
        CHECK(!pid.input_fault());
        ctl::pid::Config restored = c.config;
        restored.gains_ = {1.0f, 0.0f, 0.0f};
        ctl::pid::PID fresh(restored);
        CHECK(same_state(pid.get_state(), fresh.get_state()));
        check_continuation(pid, fresh);
    }
}

void test_entry_fault_history() {
    for (float value : invalid) {
        for (int field = 0; field < 4; ++field) {
            ctl::pid::PID pid(ctl::pid::Config{}.kp(1.0f).ki(2.0f).kd(0.5f)
                .d_filter_Tf(0.125f).max_rate_out(1.0f));
            (void)pid.calc(1.0f, 0.25f, 0.125f);
            ctl::pid::PID before = pid;
            ctl::pid::Ports ports;
            ports.meas_dot_ = &value;
            CHECK(pid.calc(field == 0 ? value : 0.5f,
                           field == 1 ? value : 0.25f,
                           field == 2 ? value : 0.125f,
                           field == 3 ? &ports : nullptr) == before.get_state().output_);
            check_unchanged(pid, before);
            check_continuation(pid, before);
        }
    }
}

void test_late_fault_preserves_history() {
    // Nonzero I/D gains during continuation expose finite history writes.
    // Warm each mutually exclusive I flag, plus output clipping and rejected dt.
    // With substituted dt=1/1000, P+D=2-125/126 > 1 and delta_I=16/125 > 1/8.
    // Separation uses error=1/2 > 1/4; the external positive limit blocks mode 2.
    for (int mode = 0; mode < 3; ++mode) {
        for (int stage = 0; stage < 2; ++stage) {
            ctl::pid::Config cfg = ctl::pid::Config{}.kp(4.0f).ki(512.0f).kd(0.5f)
                .i_range(0.125f).out_range(1.0f).max_rate_out(1.0f)
                .d_filter_Tf(0.125f).thresh_i_sep(mode == 1 ? 0.25f : 0.0f)
                .conditional_integration(mode == 2);
            ctl::pid::PID pid(cfg);
            ctl::pid::Ports ports;
            ports.limit_pos_ = true;
            (void)pid.calc(0.75f, 0.25f, 0.0f, &ports);
            CHECK(pid.status().out_saturated_ && pid.status().dt_rejected_);
            CHECK(pid.status().i_saturated_ == (mode == 0));
            CHECK(pid.status().i_frozen_ == (mode == 1));
            CHECK(pid.status().i_blocked_ == (mode == 2));

            const ctl::pid::Gains fault_gains = stage == 0
                ? ctl::pid::Gains{largest, 512.0f, 0.5f}
                : ctl::pid::Gains{4.0f, largest, 0.5f};
            pid.set_gains(fault_gains);
            ctl::pid::PID before = pid;
            // Stage 0: P overflows. Stage 1: I overflows after local D advancement.
            CHECK(pid.calc(stage == 0 ? 2.0f : 8.5f, 0.5f, 0.5f)
                == before.get_state().output_);
            check_unchanged(pid, before);

            const ctl::pid::Gains continuation{1.0f, 2.0f, 0.25f};
            pid.set_gains(continuation);
            before.set_gains(continuation);
            check_continuation(pid, before);
            CHECK(pid.input_fault());
        }
    }

    // A later ramp-boundary failure must preserve previously accepted flags
    // and ramp/filter history too. FLT_MAX/2 + FLT_MAX*0.001 is finite, while
    // adding the next half-range step exceeds the IEEE binary32 upper bound.
    ctl::pid::PID pid(ctl::pid::Config{}.max_rate_out(largest).d_filter_Tf(0.125f));
    ctl::pid::InitialState seed;
    seed.integral_ = largest;
    seed.output_ = largest * 0.5f;
    CHECK(pid.initialize(seed));
    (void)pid.calc(0.0f, 0.0f, 0.0f);
    CHECK(pid.status().dt_rejected_ && !pid.input_fault());
    ctl::pid::PID before = pid;
    CHECK(pid.calc(0.5f, 0.25f, 0.5f) == before.get_state().output_);
    check_unchanged(pid, before);
    const ctl::pid::Gains continuation{1.0f, 2.0f, 0.25f};
    pid.set_gains(continuation);
    before.set_gains(continuation);
    check_continuation(pid, before);
}

void test_finite_extremes_and_recovery() {
    // A disabled ramp is a true bypass even for outputs above its old sentinel step.
    ctl::pid::PID pid(ctl::pid::Config{}.kp(1.0f));
    CHECK(pid.calc(largest, 0.0f, 0.125f) == largest); // P identity, first error sum finite.
    CHECK(!pid.input_fault());
    // Second large error overflows the trapezoidal error sum, even with ki=0.
    CHECK(pid.calc(largest, 0.0f, 0.125f) == largest);
    CHECK(pid.input_fault());
    CHECK(pid.calc(0.0f, 0.0f, 0.125f) == 0.0f);
    CHECK(pid.input_fault());
    pid.reset();
    CHECK(!pid.input_fault());
    CHECK(pid.calc(-largest, 0.0f, 0.125f) == -largest);
    CHECK(!pid.input_fault());

    // Finite rejected dt keeps the existing explicit substitution policy.
    ctl::pid::PID timing(ctl::pid::Config{}.kp(1.0f));
    CHECK(timing.calc(1.0f, 0.0f, -1.0f) == 1.0f);
    CHECK(timing.status().dt_rejected_ && !timing.input_fault());
}
void test_feedforward_properties() {
    using namespace ctl::pid;
    Ports ports;
    PID direct(Config{});
    // Zero feedback and no shaping: the identity output=FF needs no tolerance.
    for (float ff : {0.5f, 1.0f, 1.0f, -0.25f, 0.0f}) {
        ports.feedforward_ = ff;
        CHECK(direct.calc(0.0f, 0.0f, 0.125f, &ports) == ff);
        CHECK(direct.get_state().ff_term_ == ff);
    }
    ports.feedforward_ = 0.5f;
    CHECK(direct.calc(0.0f, 0.0f, 0.125f, &ports) == ports.feedforward_);
    CHECK(direct.calc(0.0f, 0.0f, 0.125f) == 0.0f); // No port means zero FF.
    CHECK(direct.get_state().ff_term_ == 0.0f);

    const Config config = Config{}.kp(2).ki(2).kd(0.25f).d_filter_Tf(0.125f)
        .max_rate_out(1).out_range(1).conditional_integration(true);
    PID absent(config), zero(config);
    const float rows[][2] = {{0.75f, 0.25f}, {-0.5f, 0.5f}, {0.25f, 0.125f}};
    for (float ff : {0.0f, -0.0f}) {
        ports.feedforward_ = ff;
        for (const auto &row : rows) {
            const float a = absent.calc(row[0], row[1], 0.125f);
            const float b = zero.calc(row[0], row[1], 0.125f, &ports);
            CHECK(a == b && std::signbit(a) == std::signbit(b));
            CHECK(same_state(absent.get_state(), zero.get_state()));
            CHECK(same_status(absent.status(), zero.status()));
        }
    }

    for (float value : invalid) {
        PID interrupted(config);
        ports.feedforward_ = 1.0f;
        const float held = interrupted.calc(0.75f, 0.25f, 0.0f, &ports);
        CHECK(interrupted.status().out_saturated_ && interrupted.status().i_blocked_);
        CHECK(interrupted.status().dt_rejected_);
        PID control = interrupted;
        ports.feedforward_ = value;
        CHECK(interrupted.calc(-0.5f, 0.5f, 0.125f, &ports) == held);
        check_unchanged(interrupted, control);
        ports.feedforward_ = -0.25f;
        for (const auto &row : rows) {
            CHECK(interrupted.calc(row[0], row[1], 0.125f, &ports)
                == control.calc(row[0], row[1], 0.125f, &ports));
            CHECK(same_state(interrupted.get_state(), control.get_state()));
            CHECK(same_status(interrupted.status(), control.status()));
        }
        CHECK(interrupted.input_fault() && !control.input_fault());
        CHECK(interrupted.initialize(InitialState{}));
        CHECK(interrupted.get_state().ff_term_ == 0.0f && interrupted.input_fault());
        ports.feedforward_ = 0.5f;
        (void)interrupted.calc(0, 0, 0.125f, &ports);
        CHECK(interrupted.get_state().ff_term_ == ports.feedforward_);
        interrupted.reset();
        PID fresh(config);
        CHECK(!interrupted.input_fault());
        CHECK(same_state(interrupted.get_state(), fresh.get_state()));
        CHECK(same_status(interrupted.status(), fresh.status()));
    }

    // IEEE binary32 maximum M: M+M is out of range before any clamping.
    for (int stage = 0; stage < 3; ++stage) {
        Config cfg;
        InitialState initial;
        initial.output_ = 0.5f;
        if (stage == 0) cfg.kp(largest).out_range(1);
        if (stage == 1) { cfg.out_range(1); initial.integral_ = largest; }
        if (stage == 2) {
            cfg.ki(-4).conditional_integration(true);
            initial.integral_ = largest;
        }
        PID pid(cfg);
        CHECK(pid.initialize(initial));
        PID before = pid;
        ports.feedforward_ = largest;
        const float cmd = stage == 0 ? 1.0f : stage == 2 ? largest : 0.0f;
        // In stage 2, delta=-M cancels I to zero, but the old-I baseline overflows.
        CHECK(pid.calc(cmd, 0, 0.5f, &ports) == initial.output_);
        check_unchanged(pid, before);
        pid.reset();
        CHECK(!pid.input_fault() && pid.get_state().ff_term_ == 0.0f);
    }
}
} // namespace

int main() {
    test_configuration();
    test_limit_ranges();
    test_injection();
    test_arithmetic();
    test_entry_fault_history();
    test_late_fault_preserves_history();
    test_finite_extremes_and_recovery();
    test_feedforward_properties();
    std::printf("numeric protection failures: %d\n", failures);
    return failures ? 1 : 0;
}
