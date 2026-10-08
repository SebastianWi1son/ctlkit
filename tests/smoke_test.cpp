// ctlkit 冒烟测试（主机端）
//
// 定位：验证「库能编、基本行为符合 docs/public/spec/」的快速回归。
// 完整数值轨迹由独立 oracle 的已提交 golden 验证；本文件只用解析恒等式、
// 二进制精确算术、限幅端点与生命周期性质，不设经验容差。
//
// 注意：本文件中的断言即当前行为契约的可执行版本；行为变更时必须同步改这里。

#include <signal/deadzone/core/deadzone.hpp>
#include <pid/solver/pid_solver.hpp>
#include <signal/lpf/core/lpf.hpp>
#include <signal/ramp/core/ramp.hpp>
#include <planning/smooth_planner/core/smooth_planner.hpp>

#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <limits>
#include <type_traits>

static int g_failures = 0;

static_assert(std::numeric_limits<float>::radix == 2
    && std::numeric_limits<float>::digits >= 24, "Exact smoke anchors require binary float with at least 24 bits");

#define CHECK(cond)                                                    \
    do {                                                               \
        if (!(cond)) {                                                 \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                              \
        }                                                              \
    } while (0)

// Exact fixtures: integer gains and powers-of-two steps keep all tested
// products/sums representable in binary32 (fewer than 24 significant bits).
// Decimal dt=0.001 is used only in the documented dt-substitution equivalence,
// never with a handwritten numerical expectation.

static void test_pid_p_term() {
    ctl::pid::Config cfg;
    cfg.gains_.kp_ = 2.0f;
    cfg.out_range(100.0f);
    ctl::pid::PID pid(cfg);

    CHECK((pid.calc(1.0f, 0.0f, 0.125f) == 2.0f));   // u = kp·e
    CHECK((pid.calc(1.0f, 1.0f, 0.125f) == 0.0f));   // 误差归零 → 输出 0
}

static void test_pid_trapezoid_integral() {
    ctl::pid::Config cfg;
    cfg.gains_.ki_ = 8.0f;
    cfg.out_range(1000.0f);
    cfg.i_range(1000.0f);
    ctl::pid::PID pid(cfg);

    // 梯形积分：i = ki·dt·(e + e_prev)/2 = 8·(1/8)·(1+0)/2 = 0.5
    CHECK((pid.calc(1.0f, 0.0f, 0.125f) == 0.5f));
    // 第二拍：(1+1)/2 = 1 → 再 +1.0 → 1.5
    CHECK((pid.calc(1.0f, 0.0f, 0.125f) == 1.5f));
}

static void test_pid_derivative_on_measurement() {
    const auto cfg = ctl::pid::Config{}.kd(1.0f).out_range(100.0f).i_range(100.0f);
    ctl::pid::PID pid(cfg);
    CHECK(pid.calc(0.0f, 0.0f, 0.125f) == 0.0f);
    // -kd * delta_measure / dt = -1 * (5/4) / (1/8) = -10 exactly.
    CHECK(pid.calc(0.0f, 1.25f, 0.125f) == -10.0f);
}

static void test_pid_dt_guard() {
    const auto cfg = ctl::pid::Config{}.ki(8.0f).kd(1.0f).d_filter_Tf(0.125f);
    for (float dt : {0.0f, -1.0f, 1.0f, std::numeric_limits<float>::denorm_min()}) {
        ctl::pid::PID guarded(cfg), reference(cfg);
        // Contract: finite rejected dt is substituted with exactly 0.001f.
        // Identical effective input histories require exact equality; inputs
        // are prescribed independently of either controller's output.
        CHECK(guarded.calc(2.0f, 1.0f, dt) == reference.calc(2.0f, 1.0f, 0.001f));
        CHECK(guarded.status().dt_rejected_ && !reference.status().dt_rejected_);
        CHECK(!guarded.input_fault());
        CHECK(guarded.calc(3.0f, 2.0f, 0.125f) == reference.calc(3.0f, 2.0f, 0.125f));
        CHECK(!guarded.status().dt_rejected_);
    }
}

static void test_lpf() {
    ctl::signal::lpf::LPF lpf(0.125f);
    // alpha = (1/8)/(1/8+1/8) = 1/2 exactly
    CHECK((lpf.calc(1.0f, 0.125f) == 0.5f));

    lpf.set_state(3.0f);                          // 状态注入后从注入值连续起步
    CHECK((lpf.calc(3.0f, 0.125f) == 3.0f));

    ctl::signal::lpf::LPF passthrough(0.0f);                   // Tf=0 → 直通
    CHECK((passthrough.calc(1.25f, 0.125f) == 1.25f));
}

static void test_ramp() {
    ctl::signal::ramp::Ramp ramp(8.0f);
    // step = max_rate·dt = 1
    CHECK((ramp.calc(100.0f, 0.125f) == 1.0f));
    CHECK((ramp.calc(100.0f, 0.125f) == 2.0f));

    ramp.set_state(2.0f);
    CHECK((ramp.calc(-100.0f, 0.125f) == 1.0f));   // 反向同样限速

    // Contract identity: zero Ramp rate holds its prior state.
    ctl::signal::ramp::Ramp frozen(0.0f);
    CHECK((frozen.calc(5.0f, 0.125f) == 0.0f));
}

static void test_smooth_planner() {
    ctl::planning::smooth_planner::SmoothPlanner planner(8.0f, 0.125f);
    planner.set_state(1.0f);
    // 状态注入的连续性：目标=当前状态时不产生跳变
    CHECK((planner.calc(1.0f, 0.125f) == 1.0f));

    planner.reset();
    CHECK((planner.calc(0.0f, 0.125f) == 0.0f));
}

static void test_deadzone() {
    ctl::signal::deadzone::Deadzone soft(0.5f, true);
    CHECK((soft.calc(0.25f) == 0.125f));    // (1/4)·((1/4)/(1/2)) = 1/8, exactly representable
    CHECK((soft.calc(-0.25f) == -0.125f));  // 同号衰减
    CHECK((soft.calc(0.5f) == 0.5f));            // 边界 |e|=range 连续
    CHECK((soft.calc(1.25f) == 1.25f));            // 区外原样

    ctl::signal::deadzone::Deadzone hard(0.5f, false);
    CHECK((hard.calc(0.25f) == 0.0f));            // 硬死区带内归零
    CHECK((hard.calc(-1.25f) == -1.25f));

    ctl::signal::deadzone::Deadzone off(0.0f, true);                 // range=0 → 直通（无除零）
    CHECK((off.calc(0.75f) == 0.75f));
}

static void test_pid_nan_recovery() {
    ctl::pid::Config cfg;
    cfg.gains_.ki_ = 8.0f;
    cfg.out_range(1000.0f);
    cfg.i_range(1000.0f);
    ctl::pid::PID pid(cfg);

    // 第一拍：积分 = 8·(1/8)·(1+0)/2 = 0.5，输出 0.5（成为“上一拍输出”）
    CHECK((pid.calc(1.0f, 0.0f, 0.125f) == 0.5f));
    // 非法输入：返回上一拍输出 0.5，且不更新任何状态（含积分/D 滤波/斜坡）
    CHECK((pid.calc(std::nanf(""), 0.0f, 0.125f) == 0.5f));   // cmd = NaN
    CHECK((pid.calc(1.0f, std::nanf(""), 0.125f) == 0.5f));   // measure = NaN
    CHECK((pid.calc(1.0f, 0.0f, std::nanf("")) == 0.5f));    // dt = NaN
    // 恢复：状态没被污染，继续累积 → (1+1)/2 → +1.0 → 1.5
    CHECK((pid.calc(1.0f, 0.0f, 0.125f) == 1.5f));
}

static void test_pid_set_integral() {
    ctl::pid::Config cfg;
    cfg.out_range(100.0f);
    cfg.i_range(10.0f);   // kp/ki/kd 全 0：输出 = 积分项
    ctl::pid::PID pid(cfg);

    pid.set_integral(3.0f);
    CHECK((pid.calc(0.0f, 0.0f, 0.125f) == 3.0f));    // 注入即生效

    pid.set_integral(999.0f);                          // 注入值被 clamp 到 i_range_
    CHECK((pid.calc(0.0f, 0.0f, 0.125f) == 10.0f));
}

static void test_pid_disabled_limits() {
    // Default LimitRange values are disabled.
    ctl::pid::Config cfg;
    cfg.gains_.kp_ = 4.0f;
    cfg.gains_.ki_ = 4.0f;
    ctl::pid::PID pid(cfg);
    float out = 0.0f;
    for (int k = 0; k < 20; ++k) { out = pid.calc(1.0f, 0.0f, 0.125f); }
    CHECK((out == 13.75f));   // I=(1/4)+19·(1/2)=39/4; P=4, so output=55/4 exactly

    // Disabled integral range leaves finite injection unchanged.
    ctl::pid::Config cfg2;
    ctl::pid::PID pid2(cfg2);
    pid2.set_integral(999.0f);
    CHECK((pid2.calc(0.0f, 0.0f, 0.125f) == 999.0f));

    // Output limiting and the disabled integral range are independent.
    ctl::pid::Config cfg3;
    cfg3.gains_.ki_ = 500.0f;
    cfg3.out_range(1.0f);
    ctl::pid::PID pid3(cfg3);
    float out3 = 0.0f;
    for (int k = 0; k < 10; ++k) { out3 = pid3.calc(1.0f, 0.0f, 0.125f); }
    CHECK((out3 == 1.0f));
}

static void test_pid_observation() {
    // 观测出口（M1）：get_state() / status() / input_fault() 与 calc 同拍
    ctl::pid::Config cfg;
    cfg.gains_.kp_ = 2.0f;
    cfg.out_range(10.0f);
    cfg.i_range(10.0f);
    ctl::pid::PID pid(cfg);

    CHECK((pid.calc(1.0f, 0.0f, 0.125f) == 2.0f));            // e=1 → p=2，未饱和
    CHECK((pid.get_state().error_ == 1.0f));
    CHECK((pid.get_state().p_term_ == 2.0f));
    CHECK((pid.get_state().integral_ == 0.0f));
    CHECK((pid.get_state().output_ == 2.0f));
    CHECK(!pid.status().out_saturated_ && !pid.status().i_saturated_ && !pid.input_fault());

    // 输出饱和：kp 大到输出被钳位
    ctl::pid::Config cfg2;
    cfg2.gains_.kp_ = 100.0f;
    cfg2.out_range(10.0f);
    cfg2.i_range(10.0f);
    ctl::pid::PID pid2(cfg2);
    CHECK((pid2.calc(1.0f, 0.0f, 0.125f) == 10.0f));
    CHECK(pid2.status().out_saturated_);
    CHECK(!pid2.status().i_saturated_);                        // ki=0，积分没被钳

    // 积分饱和：ki 大到积分被预限幅钳位
    ctl::pid::Config cfg3;
    cfg3.gains_.ki_ = 2000.0f;
    cfg3.out_range(1000.0f);
    cfg3.i_range(0.5f);
    ctl::pid::PID pid3(cfg3);
    CHECK((pid3.calc(1.0f, 0.0f, 0.125f) == 0.5f));           // i=2000*(1/8)/2=125 → 钳到 0.5
    CHECK(pid3.status().i_saturated_);
    CHECK(!pid3.status().out_saturated_);

    // set_gains：成组替换，只动增益
    ctl::pid::Gains g;
    g.kp_ = 1.0f;
    pid.set_gains(g);
    CHECK((pid.calc(1.0f, 0.0f, 0.125f) == 1.0f));

    // input_fault 粘滞：置位后保持到 reset()
    ctl::pid::Config cfg4;
    ctl::pid::PID pid4(cfg4);
    CHECK(!pid4.input_fault());
    CHECK((pid4.calc(std::nanf(""), 0.0f, 0.125f) == 0.0f));   // NaN → 返回上一拍输出（初始 0）
    CHECK(pid4.input_fault());
    CHECK((pid4.calc(0.0f, 0.0f, 0.125f) == 0.0f));
    CHECK(pid4.input_fault());                                 // 仍然粘滞
    pid4.reset();
    CHECK(!pid4.input_fault());                                // reset 才清
}

static void test_pid_external_derivative() {
    const auto cfg = ctl::pid::Config{}.kd(1.0f).out_range(100.0f).i_range(100.0f);
    ctl::pid::PID pid(cfg);
    CHECK(pid.calc(0.0f, 0.0f, 0.125f) == 0.0f);
    CHECK(pid.calc(0.0f, 1.25f, 0.125f) == -10.0f); // -1*(5/4)/(1/8).
    ctl::pid::Ports ports;
    float derivative = -5.0f;
    ports.meas_dot_ = &derivative;
    CHECK(pid.calc(0.0f, 1.25f, 0.125f, &ports) == 5.0f); // -kd * (-5).
    CHECK(pid.calc(0.0f, 2.5f, 0.125f) == -10.0f);
    derivative = std::numeric_limits<float>::quiet_NaN();
    CHECK(pid.calc(0.0f, 2.5f, 0.125f, &ports) == -10.0f); // Holds last output.
    CHECK(pid.input_fault());
    CHECK(pid.calc(0.0f, 3.75f, 0.125f) == -10.0f);
    ctl::pid::Ports empty;
    CHECK(pid.calc(0.0f, 5.0f, 0.125f, &empty) == -10.0f);
}

// Analytic anchors use exact dyadic grids, not measured thresholds.

static void test_anchor_integration_order() {
    for (int n : {16, 32, 64}) {
        const float dt = 1.0f / n;
        ctl::pid::PID pid(ctl::pid::Config{}.ki(1.0f));
        for (int k = 1; k <= n; ++k) {
            const float time = k * dt;
            const float output = pid.calc(time * time, 0.0f, dt);
            CHECK(std::isfinite(output));
        }
        // For f(t)=t^2 on [0,1], the composite trapezoid identity is
        // T_n = 1/3 + 1/(6*n^2), hence 6*T_n - 2 = dt^2.
        // For n=2^m, m<=6, sample values, increments and partial sums lie
        // on the 2^(-3m-1) grid with fewer than 24 bits. All C++ operations
        // here are exact; the identity checks O(dt^2) without ratio/tolerance.
        CHECK(6.0f * pid.get_state().integral_ - 2.0f == dt * dt);
    }
}

static void test_anchor_reference_replay() {
    // Independent discrete model: y[k+1]=(7/8)y[k]+(1/8)u[k].
    // PI: kp=15/16, ki=1, dt=1/8, e[-1]=I[-1]=y[0]=0.
    // Controller C(z)=(1-(7/8)z^-1)/(1-z^-1) cancels the plant pole;
    // for a unit command u[k]=1, y[k]=1-(7/8)^k exactly.
    // These seven prescribed measurements come from that closed form, not
    // DUT feedback. Every input and intermediate has at most 22 binary bits.
    // This is reference-trajectory replay, not a coupled-system performance test.
    const float measurements[] = {0.0f, 1.0f/8.0f, 15.0f/64.0f, 169.0f/512.0f,
        1695.0f/4096.0f, 15961.0f/32768.0f, 144495.0f/262144.0f};
    ctl::pid::PID pid(ctl::pid::Config{}.kp(15.0f/16.0f).ki(1.0f));
    for (float measure : measurements) {
        CHECK(pid.calc(1.0f, measure, 0.125f) == 1.0f);
        CHECK(!pid.input_fault());
    }
}

static void test_anchor_antiwindup() {
    const auto cfg = ctl::pid::Config{}.ki(8.0f).i_range(1.0f).out_range(1.0f);
    ctl::pid::PID pid(cfg);
    for (int k = 0; k < 4; ++k) {
        // delta_i is initially 5, then 10: both exceed the enabled bounds.
        CHECK(pid.calc(10.0f, 0.0f, 0.125f) == cfg.limits_.out_range_.upper_);
        CHECK(pid.get_state().integral_ == cfg.limits_.i_range_.upper_);
    }
    // Opposite errors cancel in Tustin's first reversed increment; the next
    // increment is -10 and reaches the lower bound. No empirical step count.
    CHECK(pid.calc(-10.0f, 0.0f, 0.125f) == cfg.limits_.out_range_.upper_);
    CHECK(pid.calc(-10.0f, 0.0f, 0.125f) == cfg.limits_.out_range_.lower_);
    CHECK(pid.get_state().integral_ == cfg.limits_.i_range_.lower_);
}


static void test_i_status_semantics() {
    // T3 + 分离出口：i_saturated_ = 「被采纳的积分值真被削过」；i_frozen_ = 「本拍因分离而未积分」
    ctl::pid::Config cfg;
    cfg.gains_.ki_ = 2000.0f;
    cfg.i_range(0.5f);
    cfg.out_range(1000.0f);
    cfg.tunings_.thresh_i_sep_ = 0.125f;                                   // error=1 > 1/8 → 分离生效
    ctl::pid::PID pid(cfg);
    CHECK((pid.calc(1.0f, 0.0f, 0.125f) == 0.0f));                 // kp=0、积分被冻结 → 输出 0
    CHECK(!pid.status().i_saturated_);
    CHECK(pid.status().i_frozen_);                                   // 分离生效 → 冻结位
    CHECK((pid.get_state().integral_ == 0.0f));

    ctl::pid::Config cfg2;
    cfg2.gains_.ki_ = 2000.0f;
    cfg2.i_range(0.5f);
    cfg2.out_range(1000.0f);                                   // thresh = 0 → 不分离
    ctl::pid::PID pid2(cfg2);
    CHECK((pid2.calc(1.0f, 0.0f, 0.125f) == 0.5f));                // 输出 = 被采纳的积分（已削到 0.5）
    CHECK(pid2.status().i_saturated_);
    CHECK(!pid2.status().i_frozen_);                                 // 未分离 → 不冻结
    CHECK((pid2.get_state().integral_ == 0.5f));
}

static void test_config_chain_setters() {
    // 具名链式设置器（v0.1.1）：名字 → 字段 的映射正确；未设置的字段保持默认 0
    const ctl::pid::Config full = ctl::pid::Config{}
            .kp(1.0f).ki(2.0f).kd(3.0f)
            .out_range(4.0f).i_range(5.0f)
            .thresh_i_sep(6.0f).max_rate_out(7.0f).d_filter_Tf(8.0f);
    CHECK((full.gains_.kp_ == 1.0f) && (full.gains_.ki_ == 2.0f) && (full.gains_.kd_ == 3.0f));
    CHECK((full.limits_.out_range_.upper_ == 4.0f) && (full.limits_.i_range_.upper_ == 5.0f));
    CHECK((full.tunings_.thresh_i_sep_ == 6.0f) && (full.tunings_.max_rate_out_ == 7.0f) &&
          (full.tunings_.d_filter_Tf_ == 8.0f));

    const ctl::pid::Config part = ctl::pid::Config{}.kp(9.0f);        // 只设一个
    CHECK((part.gains_.kp_ == 9.0f) && (part.gains_.ki_ == 0.0f) && (part.gains_.kd_ == 0.0f));
    CHECK(!part.limits_.out_range_.enabled_ && !part.limits_.i_range_.enabled_);
    CHECK((part.tunings_.thresh_i_sep_ == 0.0f) && (part.tunings_.max_rate_out_ == 0.0f) &&
          (part.tunings_.d_filter_Tf_ == 0.0f));
    CHECK(!part.tunings_.conditional_integration_);
    ctl::pid::Config conditional;
    CHECK(&conditional.conditional_integration(true) == &conditional);
    CHECK(conditional.tunings_.conditional_integration_);
    CHECK(!conditional.conditional_integration(false).tunings_.conditional_integration_);

    // 链式表达式作聚合初始化器的元素（下游 foc::Config 那种嵌套聚合的用法）
    struct Wrapper { ctl::pid::Config pid_; float k; };
    const Wrapper w{ctl::pid::Config{}.kp(2.0f).i_range(3.0f), 1.0f};
    CHECK((w.pid_.gains_.kp_ == 2.0f) && (w.pid_.limits_.i_range_.upper_ == 3.0f) && (w.k == 1.0f));

#if __cplusplus >= 201703L
    // 聚合性守卫：位置初始化（下游 Config 聚合）依赖它 —— 加成员函数可以，加构造函数不行
    static_assert(std::is_aggregate<ctl::pid::Config>::value,
                  "PIDConfig 必须保持聚合类型：位置初始化与下游聚合配置依赖它");
#endif
}

static void test_uncovered_paths() {
    // T8：把"调用方保证 dt>0"以外的边界现状钉住（文档口径见各 spec）
    ctl::signal::lpf::LPF lpf0(0.125f);
    CHECK((lpf0.calc(1.0f, 0.0f) == 0.0f));                        // dt=0 → α=0 → 冻结在 prev_
    ctl::signal::lpf::LPF lpf_nan(0.125f);
    const float ln = lpf_nan.calc(std::nanf(""), 0.125f);
    CHECK(ln != ln);                                                 // NaN 透传（LPF 无守卫）
    ctl::signal::ramp::Ramp ramp_nan(10.0f);
    CHECK((ramp_nan.calc(5.0f, std::nanf("")) == 5.0f));           // NaN dt → 比较全假 → 原样透传
    ctl::signal::ramp::Ramp ramp0(10.0f);
    CHECK((ramp0.calc(5.0f, 0.0f) == 0.0f));                       // dt=0 → step=0 → 冻结
    ctl::signal::deadzone::Deadzone dz(0.5f, true);
    const float dn = dz.calc(std::nanf(""));
    CHECK(dn != dn);                                                 // NaN 透传（Deadzone 无守卫）
}

int main() {
    test_pid_p_term();
    test_pid_trapezoid_integral();
    test_pid_derivative_on_measurement();
    test_pid_dt_guard();
    test_pid_nan_recovery();
    test_pid_set_integral();
    test_pid_disabled_limits();
    test_pid_observation();
    test_pid_external_derivative();
    test_anchor_integration_order();
    test_anchor_reference_replay();
    test_anchor_antiwindup();
    test_i_status_semantics();
    test_config_chain_setters();
    test_uncovered_paths();
    test_lpf();
    test_ramp();
    test_smooth_planner();
    test_deadzone();

    if (g_failures == 0) {
        std::printf("ctlkit smoke test: all checks passed\n");
        return 0;
    }
    std::printf("ctlkit smoke test: %d check(s) failed\n", g_failures);
    return 1;
}
