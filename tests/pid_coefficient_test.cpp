#include "pid/solver/pid_solver.hpp"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

// The PID keeps its dt-dependent factors between steps. Two checks that the cache never changes a bit:
//  1. Spec formulas: an independent step model written from docs/public/spec/pid.md ("每拍计算",
//     "反算抗饱和") and lpf.md, in the documented operand order, chained on its own history. The
//     values are not dyadic, so any change of association shows up; every comparison is bitwise
//     because both sides perform the same binary32 operations in the same order.
//  2. Cache-free twin (oracle level 5): before every step a fresh PID restored from the cached
//     PID's snapshot (empty cache) must produce the same bits, across dt changes, set_gains and restore.
using namespace ctl::pid;
int failures = 0;
#define CHECK(condition) do { if (!(condition)) { \
    std::printf("FAIL line %d: %s\n", __LINE__, #condition); ++failures; \
} } while (false)

namespace {

std::uint32_t bits(float value) {
    std::uint32_t word;
    std::memcpy(&word, &value, sizeof(word));
    return word;
}

struct Model {
    float kp, ki, kd, Tf, Tt;
    float out_limit;  // Symmetric output range when positive; disabled otherwise.
    float integral = 0.0f, error_prev = 0.0f, measure_prev = 0.0f, derivative_prev = 0.0f;
};

struct Expected {
    float p, d, i_used, output, integral_next;
};

Expected model_step(Model &m, float command, float measure, float dt) {
    const float error = command - measure;
    const float p = m.kp * error;
    const float factor = -m.kd * (1.0f / dt);
    const float raw = factor * (measure - m.measure_prev);
    const float alpha = dt / (m.Tf + dt);
    const float d = alpha * raw + (1.0f - alpha) * m.derivative_prev;
    const float delta = m.ki * dt * 0.5f * (error + m.error_prev);
    const float i_used = m.integral + delta;
    const float request = (p + d) + i_used;
    float output = request;
    if (m.out_limit > 0.0f) { output = request > m.out_limit ? m.out_limit : request < -m.out_limit ? -m.out_limit : request; }
    float next = i_used;
    if (m.Tt > 0.0f && output != request) { next = i_used + (dt / (m.Tt + dt)) * (output - request); }
    m.integral = next;
    m.error_prev = error;
    m.measure_prev = measure;
    m.derivative_prev = d;
    return {p, d, i_used, output, next};
}

Config config_of(const Model &m) {
    Config c = Config{}.kp(m.kp).ki(m.ki).kd(m.kd).d_filter_Tf(m.Tf).back_calculation_Tt(m.Tt);
    if (m.out_limit > 0.0f) { c.out_range(m.out_limit); }
    return c;
}

struct Step {
    float command, measure, dt;
};

// dt alternates, repeats and returns to earlier values, so the cache is reused, replaced and rebuilt.
const Step steps[] = {
    {1.3f, 0.0f, 0.0013f}, {1.3f, 0.17f, 0.0013f}, {1.3f, 0.41f, 0.0007f}, {-0.9f, 0.63f, 0.0007f},
    {-0.9f, 0.29f, 0.0013f}, {2.7f, -0.11f, 0.0031f}, {2.7f, 0.37f, 0.0013f}, {0.3f, 0.52f, 0.0031f},
};

void test_spec_formulas(Model model) {
    PID pid(config_of(model));
    for (const auto &step : steps) {
        const auto expected = model_step(model, step.command, step.measure, step.dt);
        const auto result = pid.solve(step.command, step.measure, step.dt);
        const auto &state = pid.get_state();
        const auto history = pid.snapshot().history_;
        CHECK(result.error_ == Error::none);
        CHECK(bits(state.p_term_) == bits(expected.p));
        CHECK(bits(state.d_term_) == bits(expected.d) && bits(history.output_derivative_) == bits(expected.d));
        CHECK(bits(state.integral_) == bits(expected.i_used));
        CHECK(bits(result.value_) == bits(expected.output));
        CHECK(bits(history.integral_) == bits(expected.integral_next));
    }
}

std::vector<std::uint32_t> observe(const PID &pid, const Result &result) {
    const auto s = pid.snapshot();
    const auto &h = s.history_;
    const auto &v = s.state_;
    return {bits(result.value_), static_cast<std::uint32_t>(result.error_),
            bits(h.integral_), bits(h.error_previous_), bits(h.measure_previous_), bits(h.output_derivative_),
            bits(h.output_previous_), bits(v.p_term_), bits(v.d_term_), bits(v.integral_), bits(v.output_)};
}

// A fresh instance has no cached factors; it must agree with the cached one on every step.
void step_against_fresh(PID &cached, const Config &configuration, const Step &step) {
    PID fresh(configuration);
    CHECK(fresh.restore(cached.snapshot()));
    const auto a = cached.solve(step.command, step.measure, step.dt);
    const auto b = fresh.solve(step.command, step.measure, step.dt);
    CHECK(observe(cached, a) == observe(fresh, b));
}

void test_cache_free_twin() {
    const Config base = Config{}.kp(1.7f).ki(23.0f).kd(0.019f).d_filter_Tf(0.0041f)
        .out_range(3.0f).back_calculation_Tt(0.011f);
    PID cached(base);
    for (const auto &step : steps) { step_against_fresh(cached, base, step); }
    // Retuned in place at the dt the cache holds (steps[0].dt): the cached factors must be dropped.
    step_against_fresh(cached, base, {0.5f, 0.1f, steps[0].dt});
    cached.set_gains(Gains{0.6f, 41.0f, 0.037f});
    for (const auto &step : steps) { step_against_fresh(cached, base, step); }
    // Restored to a snapshot with other gains, at the dt the cache already holds.
    PID other(base);
    other.set_gains(Gains{2.9f, 7.0f, 0.0083f});
    (void)other.solve(0.5f, 0.1f, steps[0].dt);
    (void)cached.solve(0.5f, 0.1f, steps[0].dt);
    CHECK(cached.restore(other.snapshot()));
    for (const auto &step : steps) { step_against_fresh(cached, base, step); }
}

}  // namespace

int main() {
    test_spec_formulas({1.7f, 23.0f, 0.019f, 0.0041f, 0.0f, 0.0f});        // Unlimited, no feedback.
    test_spec_formulas({1.7f, 23.0f, 0.019f, 0.0f, 0.011f, 0.9f});         // Saturating, Tf = 0, feedback.
    // Filter and feedback together. With Tf = Tt = 0.0057, rewriting dt / (T + dt) as 1 / (T / dt + 1)
    // or 1 - alpha as T / (T + dt) rounds differently at dt = 0.0013 and 0.0031 (checked in binary32).
    test_spec_formulas({0.6f, 41.0f, 0.037f, 0.0057f, 0.0057f, 1.1f});
    test_cache_free_twin();
    std::printf("PID coefficients: %d failures\n", failures);
    return failures ? 1 : 0;
}
