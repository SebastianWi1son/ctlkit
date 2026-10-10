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
    CHECK(!d.ramp_limited_ && !d.feedback_saturated_);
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
            .max_rate_out(get("max_rate_out")).thresh_i_sep(get("thresh_i_sep"))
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
        CHECK(d.dt_used_ == dt && d.integral_next_ == r[29]);
        if (r[46] != 0) {
            CHECK(std::isnan(d.output_requested_) && std::isnan(d.output_limited_));
            CHECK(d.integral_feedback_ == 0 && !d.ramp_limited_ && !d.feedback_saturated_);
        } else {
            const float request = ((r[36] + r[37]) + r[40]) + r[38];
            const float limited = c.limits_.out_range_.enabled_
                ? std::max(get("out_lower"), std::min(get("out_upper"), request)) : request;
            const float feedback = get("back_calculation_Tt") > 0 && r[39] != request
                ? (dt / (get("back_calculation_Tt") + dt)) * (r[39] - request) : 0.0f;
            CHECK(d.output_requested_ == request && d.output_limited_ == limited);
            CHECK(d.ramp_limited_ == (r[39] != limited));
            CHECK(d.integral_feedback_ == feedback);
            CHECK(d.feedback_saturated_ == (r[29] != r[38] + feedback));
        }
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
        if (scenario == 6) { c.kp(largest).out_range(LimitMode::unlimited).back_calculation_Tt(0.125f).max_rate_out(0.5f); }
        PID pid(c);
        PID ordinary(c);
        if (scenario != 0) {
            const float seed = scenario == 6 ? -largest : -1.0f;
            CHECK(pid.initialize(InitialState{0, 0, 0, 0, seed}));
            CHECK(ordinary.initialize(InitialState{0, 0, 0, 0, seed}));
        }
        d = {1, 2, 3, 4, 5, true, true}; // Poison: every failure must clear it.
        Ports ports;
        ports.feedforward_ = scenario == 3 ? nan : 0;
        ports.tracking_ = scenario == 4;
        ports.tracking_output_ = 2;
        const float command = scenario == 1 ? nan : scenario == 5 ? 2.0f : 1.0f;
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
    PID extreme(Config{}.kp(largest).max_rate_out(0.5f));
    CHECK(extreme.initialize(InitialState{0, 0, 0, 0, -largest}));
    CHECK(extreme.solve_with_diagnostics(1, 0, 0.125f, d).error_ == Error::none);
    CHECK(d.output_requested_ == largest && d.integral_feedback_ == 0);
    PID rejected(Config{}, PeriodPolicy{0.125f, 0.125f, 0.125f, PeriodAction::reject});
    CHECK(rejected.solve_with_diagnostics(0, 0, 1, d).error_ == Error::invalid_dt);
    empty(d);
    const Config c = Config{}.kp(largest);
    d = {1, 2, 3, 4, 5, true, true};
    CHECK(Core::calc_with_diagnostics(c, History{}, StepInput{2, 0, 0.125f}, d).error_ == CoreError::numerical_failure);
    empty(d);
}

int main(int argc, char **argv) {
    CHECK(argc > 1);
    for (int i = 1; i < argc; ++i) { replay(argv[i]); }
    lifecycle();
    std::printf("PID diagnostics: %d failures; Diagnostics=%zu bytes\n", failures, sizeof(Diagnostics));
    return failures ? 1 : 0;
}
