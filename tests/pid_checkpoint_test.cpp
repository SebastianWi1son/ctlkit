#include "pid/solver/pid_solver.hpp"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

// Property (oracle level 5): after rollback a PID must be bit-identical to a twin with the
// same configuration that never made the rolled-back calls, and stay identical afterwards.
// Expectations come from the twin, never from the checkpoint itself; inputs are fixed tables.
using namespace ctl::pid;
int failures = 0;
#define CHECK(condition) do { if (!(condition)) { \
    std::printf("FAIL line %d: %s\n", __LINE__, #condition); ++failures; \
} } while (false)

namespace {

const float nan = std::numeric_limits<float>::quiet_NaN();

std::uint32_t bits(float value) {
    std::uint32_t word;
    std::memcpy(&word, &value, sizeof(word));
    return word;
}

// Everything observable about a controller, bit for bit (signed zero and NaN payloads included).
std::vector<std::uint32_t> observe(const PID &pid) {
    const auto s = pid.snapshot();
    const auto &g = s.configuration_.gains_;
    const auto &h = s.history_;
    const auto &v = s.state_;
    const auto &b = s.status_;
    return {bits(g.kp_), bits(g.ki_), bits(g.kd_),
            bits(h.integral_), bits(h.error_previous_), bits(h.measure_previous_),
            bits(h.output_derivative_), bits(h.output_previous_), h.integral_frozen_,
            bits(v.error_), bits(v.p_term_), bits(v.d_term_), bits(v.integral_), bits(v.output_), bits(v.ff_term_),
            b.out_saturated_, b.i_saturated_, b.i_frozen_, b.dt_rejected_, b.i_blocked_, b.tracking_,
            s.input_fault_, static_cast<std::uint32_t>(pid.configuration_error())};
}

struct Step {
    float command;
    float measure;
    float dt;
    float feedforward;
};

const Step prefix[] = {
    {1.0f, 0.0f, 0.125f, 0.0f}, {1.0f, 0.25f, 0.125f, 0.0f},
    {-0.5f, 0.5f, 0.0625f, 0.125f}, {2.0f, 0.125f, 0.125f, 0.0f},  // Last step saturates the output.
};
const Step suffix[] = {
    {0.5f, 0.0f, 0.125f, 0.0f}, {0.25f, 0.375f, 0.0625f, -0.25f}, {-2.0f, 0.0f, 0.125f, 0.0f},
};

Config features() {
    return Config{}.kp(2.0f).ki(4.0f).kd(0.5f).d_filter_Tf(0.0625f).out_range(1.5f).i_range(1.0f)
        .thresh_i_sep(0.75f).thresh_i_resume(0.25f).i_sep_hysteresis(true)
        .conditional_integration(true).back_calculation_Tt(0.25f);
}

Result run(PID &pid, const Step &step) {
    Ports ports;
    ports.feedforward_ = step.feedforward;
    return pid.solve(step.command, step.measure, step.dt, &ports);
}

void run_prefix(PID &pid, bool faulted) {
    for (const auto &step : prefix) { (void)run(pid, step); }
    if (faulted) { (void)pid.solve(nan, 0.0f, 0.125f); }  // Leaves the sticky fault set.
}

// Every kind of call a rolled-back tick could make, including rejected ones and reset.
void excursion(PID &pid) {
    (void)pid.solve(3.0f, -1.0f, 0.125f);
    (void)pid.solve(nan, 0.0f, 0.125f);
    Diagnostics diagnostics;
    Ports ports;
    ports.feedforward_ = 0.25f;
    (void)pid.solve_with_diagnostics(0.5f, 0.125f, 0.25f, diagnostics, &ports);
    ports.tracking_ = true;
    ports.tracking_output_ = 0.5f;
    (void)pid.solve(0.0f, 0.0f, 0.125f, &ports);
    pid.set_integral(0.5f);
    pid.set_gains(Gains{nan, 1.0f, 1.0f});  // Rejected: only the fault changes.
    (void)pid.solve(1.0f, 0.0f, 1.0f);
    CHECK(pid.initialize(InitialState{0.25f, -0.25f, 0.5f, 0.125f, 1.0f}));
    (void)run(pid, suffix[0]);
    pid.reset();
    (void)run(pid, suffix[1]);
}

void continue_together(PID &rolled, PID &twin) {
    CHECK(observe(rolled) == observe(twin));
    for (const auto &step : suffix) {
        const auto a = run(rolled, step);
        const auto b = run(twin, step);
        CHECK(bits(a.value_) == bits(b.value_) && a.error_ == b.error_);
        CHECK(observe(rolled) == observe(twin));
    }
}

void test_rollback_matches_twin(bool faulted) {
    PID rolled(features());
    PID twin(features());
    run_prefix(rolled, faulted);
    run_prefix(twin, faulted);
    const auto saved = rolled.checkpoint();
    excursion(rolled);
    CHECK(observe(rolled) != observe(twin));  // The excursion must change what rollback restores.
    rolled.rollback(saved);
    continue_together(rolled, twin);
}

void test_checkpoint_is_pure() {
    PID pid(features());
    run_prefix(pid, true);
    const auto before = observe(pid);
    const auto saved = pid.checkpoint();
    CHECK(observe(pid) == before);
    pid.rollback(saved);  // Rolling back to the present is a no-op.
    CHECK(observe(pid) == before);
}

// Accepted gains are configuration: rollback keeps the current gains and validation result.
void test_rollback_keeps_configuration() {
    const Gains retuned{1.0f, 2.0f, 0.25f};
    PID rolled(features());
    PID twin(features());
    run_prefix(rolled, false);
    run_prefix(twin, false);
    const auto saved = rolled.checkpoint();
    excursion(rolled);
    rolled.set_gains(retuned);
    (void)run(rolled, suffix[2]);
    rolled.rollback(saved);
    twin.set_gains(retuned);
    continue_together(rolled, twin);

    // A repair by set_gains survives rollback; the restored fault latch is the checkpoint's.
    PID repaired(Config{}.kp(nan));
    PID reference(Config{}.kp(nan));
    const auto broken = repaired.checkpoint();
    repaired.set_gains(Gains{1.0f, 0.0f, 0.0f});
    reference.set_gains(Gains{1.0f, 0.0f, 0.0f});
    CHECK(repaired.configuration_error() == Error::none);
    repaired.reset();  // Clears the fault now that the configuration is valid.
    repaired.rollback(broken);
    CHECK(repaired.configuration_error() == Error::none && repaired.input_fault());
    continue_together(repaired, reference);
}

}  // namespace

int main() {
    test_rollback_matches_twin(false);
    test_rollback_matches_twin(true);
    test_checkpoint_is_pure();
    test_rollback_keeps_configuration();
    std::printf("PID checkpoint: %d failures; Checkpoint=%zu bytes, Snapshot=%zu bytes\n",
                failures, sizeof(Checkpoint), sizeof(Snapshot));
    return failures ? 1 : 0;
}
