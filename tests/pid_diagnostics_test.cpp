#include "pid/solver/pid_solver.hpp"
#include "pid/core/pid.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace ctl::pid;
int failures = 0;
#define CHECK(condition) do { if (!(condition)) { \
    std::printf("FAIL line %d: %s\n", __LINE__, #condition); ++failures; \
} } while (false)

std::array<float, 19> runtime(const Snapshot &s) {
    const auto &h = s.history_;
    const auto &v = s.state_;
    const auto &b = s.status_;
    return {h.integral_, h.error_previous_, h.measure_previous_, h.output_derivative_, h.output_previous_,
        static_cast<float>(h.integral_frozen_), v.error_, v.p_term_, v.d_term_, v.integral_, v.output_, v.ff_term_,
        static_cast<float>(b.out_saturated_), static_cast<float>(b.i_saturated_), static_cast<float>(b.i_frozen_),
        static_cast<float>(b.dt_rejected_), static_cast<float>(b.i_blocked_), static_cast<float>(b.tracking_),
        static_cast<float>(s.input_fault_)};
}

void empty(const Diagnostics &d) {
    CHECK(std::isnan(d.dt_used_) && std::isnan(d.output_requested_) && std::isnan(d.output_limited_)
        && std::isnan(d.integral_feedback_) && std::isnan(d.integral_next_));
    CHECK(!d.feedback_saturated_);
}

void replay(const char *path) {
    std::ifstream file(path);
    CHECK(file.good());
    std::map<std::string, float> params;
    std::string line;
    int rows = 0;
    while (std::getline(file, line)) {
        if (line.rfind("# params: ", 0) == 0) {
            std::istringstream fields(line.substr(10));
            std::string token;
            while (fields >> token) {
                const auto position = token.find('=');
                CHECK(position != std::string::npos);
                params.emplace(token.substr(0, position), std::stof(token.substr(position+1)));
            }
        }
        if (line.empty() || line[0] == '#') { continue; }
        std::vector<float> r;
        std::istringstream values(line);
        float value;
        while (values >> value) { r.push_back(value); }
        CHECK(r.size() == 48);
        if (r.size() != 48) { continue; }
        const auto get = [&](const char *key) { return params.count(key) ? params.at(key) : 0.0f; };
        Config c;
        c.kp(get("kp")).ki(get("ki")).kd(get("kd")).d_filter_Tf(get("d_filter_Tf"))
            .thresh_i_sep(get("thresh_i_sep"))
            .thresh_i_resume(get("thresh_i_resume")).i_sep_hysteresis(get("i_sep_hysteresis") != 0)
            .conditional_integration(get("conditional_integration") != 0).back_calculation_Tt(get("back_calculation_Tt"));
        c.limits_.out_range_ = {get("out_enabled") != 0, get("out_lower"), get("out_upper")};
        c.limits_.i_range_ = {get("i_enabled") != 0, get("i_lower"), get("i_upper")};
        Snapshot before;
        before.configuration_ = c;
        before.history_ = {r[0], r[1], r[2], r[3], r[4], r[5] != 0};
        before.state_ = {r[6], r[7], r[8], r[9], r[10], r[11]};
        before.status_ = {r[12] != 0, r[13] != 0, r[14] != 0, r[15] != 0, r[16] != 0, r[17] != 0};
        before.input_fault_ = r[18] != 0;
        PID pid(c), ordinary(c);
        CHECK(pid.restore(before) && ordinary.restore(before));
        Ports ports;
        ports.meas_dot_ = r[23] != 0 ? &r[22] : nullptr;
        ports.limit_pos_ = r[24] != 0;
        ports.limit_neg_ = r[25] != 0;
        ports.feedforward_ = r[26];
        ports.tracking_ = r[27] != 0;
        ports.tracking_output_ = r[28];
        Diagnostics d;
        const auto result = pid.solve_with_diagnostics(r[19], r[20], r[21], d, &ports);
        const auto baseline = ordinary.solve(r[19], r[20], r[21], &ports);
        CHECK(result.error_ == Error::none && result.value_ == r[39]);
        CHECK(baseline.error_ == result.error_ && baseline.value_ == result.value_);
        CHECK(runtime(pid.snapshot()) == runtime(ordinary.snapshot()));
        const auto actual = runtime(pid.snapshot());
        for (std::size_t i = 0; i < actual.size(); ++i) { CHECK(actual[i] == r[29+i]); }
        // Expected components/history come from the committed independent CSV,
        // never from the DUT. Fraction validation proves every operation below
        // exact for these fixtures; no guessed tolerance or DUT-generated input.
        const float dt = r[44] != 0 ? PeriodPolicy{}.dt_fallback_ : r[21];
        const auto check_diagnostics = [&](const Diagnostics &delivered) {
            CHECK(delivered.dt_used_ == dt && delivered.integral_next_ == r[29]);
            if (r[46] != 0) {
                CHECK(std::isnan(delivered.output_requested_) && std::isnan(delivered.output_limited_));
                CHECK(delivered.integral_feedback_ == 0 && !delivered.feedback_saturated_);
            } else {
                const float request = ((r[36] + r[37]) + r[40]) + r[38];
                const float limited = c.limits_.out_range_.enabled_
                    ? std::max(get("out_lower"), std::min(get("out_upper"), request)) : request;
                const float feedback = get("back_calculation_Tt") > 0 && r[39] != request
                    ? (dt / (get("back_calculation_Tt") + dt)) * (r[39] - request) : 0.0f;
                CHECK(delivered.output_requested_ == request && delivered.output_limited_ == limited);
                CHECK(r[39] == limited); // The output stage only applies the amplitude range.
                CHECK(delivered.integral_feedback_ == feedback);
                CHECK(delivered.feedback_saturated_ == (r[29] != r[38] + feedback));
            }
        };
        check_diagnostics(d);
        // Core's diagnostic entry no longer sits on the PID path, so replay the same row
        // through it against the same CSV expectations, starting from a poisoned object.
        StepInput input{r[19], r[20], dt, r[23] != 0 ? r[22] : 0.0f, r[23] != 0, r[24] != 0, r[25] != 0,
                        r[26], r[27] != 0, r[27] != 0 ? r[28] : 0.0f};
        Diagnostics core = {1, 2, 3, 4, 5, true};
        const auto candidate = Core::calc_with_diagnostics(c, before.history_, input, core);
        CHECK(candidate.error_ == CoreError::none);
        const auto &h = candidate.history_;
        const auto &v = candidate.observation_;
        const auto &b = candidate.status_;
        const std::array<float, 17> stepped = {h.integral_, h.error_previous_, h.measure_previous_,
            h.output_derivative_, h.output_previous_, static_cast<float>(h.integral_frozen_),
            v.error_, v.p_term_, v.d_term_, v.integral_, v.output_, v.ff_term_,
            static_cast<float>(b.out_saturated_), static_cast<float>(b.i_saturated_),
            static_cast<float>(b.i_frozen_), static_cast<float>(b.i_blocked_), static_cast<float>(b.tracking_)};
        const std::array<float, 17> recorded = {r[29], r[30], r[31], r[32], r[33], r[34], r[35], r[36], r[37],
            r[38], r[39], r[40], r[41], r[42], r[43], r[45], r[46]};
        CHECK(stepped == recorded);
        check_diagnostics(core);
        ++rows;
    }
    CHECK(rows > 0);
}

void lifecycle() {
    Diagnostics d;
    empty(d);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float largest = std::numeric_limits<float>::max();
    for (int scenario = 0; scenario < 7; ++scenario) {
        Config c = Config{}.kp(1).ki(2).kd(0.5f).d_filter_Tf(0.125f).out_range(1).i_range(1);
        if (scenario == 0) { c.kp(nan); }
        if (scenario == 5) { c.kp(largest); }
        // Late failure after the output stage: I=(2^23+3)*2^103 and P=-FLT_MAX give
        // request=-(3*2^23-5)*2^103, an odd multiple of half an ulp, so binary32
        // ties-to-even rounds it to -12582910*2^104. With alpha=dt/(Tt+dt)=1
        // (2^-30 is below half an ulp of 1/8), the feedback candidate is exactly
        // (2^25-1)*2^103 = FLT_MAX + ulp/2, which ties-to-even rounds to infinity.
        const float late_integral = std::ldexp(8388611.0f, 103);
        if (scenario == 6) {
            c = Config{}.kp(1).out_range(LimitMode::zero).back_calculation_Tt(std::ldexp(1.0f, -30));
        }
        PID pid(c);
        PID ordinary(c);
        if (scenario != 0) {
            const InitialState seed = scenario == 6 ? InitialState{0, 0, late_integral, 0, 0}
                                                    : InitialState{0, 0, 0, 0, -1.0f};
            CHECK(pid.initialize(seed));
            CHECK(ordinary.initialize(seed));
        }
        d = {1, 2, 3, 4, 5, true}; // Poison: every failure must clear it.
        Ports ports;
        ports.feedforward_ = scenario == 3 ? nan : 0;
        ports.tracking_ = scenario == 4;
        ports.tracking_output_ = 2;
        const float command = scenario == 1 ? nan : scenario == 5 ? 2.0f : scenario == 6 ? -largest : 1.0f;
        const float dt = scenario == 2 ? nan : 0.125f;
        const auto previous = runtime(pid.snapshot());
        const auto result = pid.solve_with_diagnostics(command, 0, dt, d, &ports);
        const auto baseline = ordinary.solve(command, 0, dt, &ports);
        const Error expected[] = {Error::invalid_configuration, Error::invalid_input, Error::invalid_dt,
            Error::invalid_input, Error::tracking_unreachable, Error::numerical_failure, Error::numerical_failure};
        CHECK(result.error_ == expected[scenario] && baseline.error_ == result.error_ && baseline.value_ == result.value_);
        empty(d);
        auto rejected = runtime(pid.snapshot());
        rejected.back() = previous.back(); // The only mutation is sticky fault.
        CHECK(rejected == previous && runtime(pid.snapshot()) == runtime(ordinary.snapshot()));
    }
    PID pid(Config{}.kp(1), PeriodPolicy{0.125f, 0.125f, 0.125f, PeriodAction::substitute});
    CHECK(pid.solve_with_diagnostics(1, 0, 1, d).error_ == Error::none);
    CHECK(d.dt_used_ == 0.125f && pid.status().dt_rejected_);
    const float requested = d.output_requested_;
    pid.reset();
    CHECK(d.output_requested_ == requested); // Caller-owned value has no lifecycle coupling.
    // Diagnostics must not introduce subtraction overflow when feedback is off.
    PID extreme(Config{}.kp(largest));
    CHECK(extreme.initialize(InitialState{0, 0, 0, 0, -largest}));
    CHECK(extreme.solve_with_diagnostics(1, 0, 0.125f, d).error_ == Error::none);
    CHECK(d.output_requested_ == largest && d.integral_feedback_ == 0);
    PID rejected(Config{}, PeriodPolicy{0.125f, 0.125f, 0.125f, PeriodAction::reject});
    CHECK(rejected.solve_with_diagnostics(0, 0, 1, d).error_ == Error::invalid_dt);
    empty(d);
    const Config c = Config{}.kp(largest);
    d = {1, 2, 3, 4, 5, true};
    CHECK(Core::calc_with_diagnostics(c, History{}, StepInput{2, 0, 0.125f}, d).error_ == CoreError::numerical_failure);
    empty(d);
    // Scenario 6 through Core: the output stage has already written its fields when the
    // feedback candidate overflows (derivation above), and none of them may leak.
    const Config late = Config{}.kp(1).out_range(LimitMode::zero).back_calculation_Tt(std::ldexp(1.0f, -30));
    History seeded;
    seeded.integral_ = std::ldexp(8388611.0f, 103);
    d = {1, 2, 3, 4, 5, true};
    CHECK(Core::calc_with_diagnostics(late, seeded, StepInput{-largest, 0, 0.125f}, d).error_
          == CoreError::numerical_failure);
    empty(d);
}

int main(int argc, char **argv) {
    CHECK(argc > 1);
    for (int i = 1; i < argc; ++i) { replay(argv[i]); }
    lifecycle();
    std::printf("PID diagnostics: %d failures; Diagnostics=%zu bytes\n", failures, sizeof(Diagnostics));
    return failures ? 1 : 0;
}
