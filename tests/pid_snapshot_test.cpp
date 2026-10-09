#include "pid/solver/pid_solver.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <initializer_list>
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

std::array<float, 34> fields(const Snapshot &s) {
    const auto &c = s.configuration_;
    const auto &h = s.history_;
    const auto &v = s.state_;
    const auto &b = s.status_;
    return {c.gains_.kp_, c.gains_.ki_, c.gains_.kd_, c.limits_.out_range_.lower_, c.limits_.out_range_.upper_,
            c.limits_.i_range_.lower_, c.limits_.i_range_.upper_, c.tunings_.thresh_i_sep_, c.tunings_.max_rate_out_,
            c.tunings_.d_filter_Tf_, c.tunings_.thresh_i_resume_, c.tunings_.back_calculation_Tt_,
            s.period_policy_.dt_min_, s.period_policy_.dt_max_, s.period_policy_.dt_fallback_,
            h.integral_, h.error_previous_, h.measure_previous_, h.output_derivative_, h.output_previous_,
            static_cast<float>(h.integral_frozen_), v.error_, v.p_term_, v.d_term_, v.integral_, v.output_, v.ff_term_,
            static_cast<float>(b.out_saturated_), static_cast<float>(b.i_saturated_), static_cast<float>(b.i_frozen_),
            static_cast<float>(b.dt_rejected_), static_cast<float>(b.i_blocked_), static_cast<float>(b.tracking_),
            static_cast<float>(s.input_fault_)};
}

bool same_image(const Snapshot &a, const Snapshot &b) {
    const auto first = fields(a), second = fields(b);
    for (std::size_t i = 0; i < first.size(); ++i) {
        if (std::memcmp(&first[i], &second[i], sizeof(float)) != 0) { return false; }
    }
    return a.version_ == b.version_ && a.period_policy_.action_ == b.period_policy_.action_
        && a.configuration_.limits_.out_range_.enabled_ == b.configuration_.limits_.out_range_.enabled_
        && a.configuration_.limits_.i_range_.enabled_ == b.configuration_.limits_.i_range_.enabled_
        && a.configuration_.tunings_.conditional_integration_ == b.configuration_.tunings_.conditional_integration_
        && a.configuration_.tunings_.i_sep_hysteresis_ == b.configuration_.tunings_.i_sep_hysteresis_;
}

Config configuration(const std::map<std::string, float> &p) {
    const auto get = [&](const std::string &key) { const auto it = p.find(key); return it == p.end() ? 0.0f : it->second; };
    Config c;
    c.gains_ = {get("kp"), get("ki"), get("kd")};
    c.limits_.out_range_ = {get("out_enabled") != 0.0f, get("out_lower"), get("out_upper")};
    c.limits_.i_range_ = {get("i_enabled") != 0.0f, get("i_lower"), get("i_upper")};
    c.tunings_.thresh_i_sep_ = get("thresh_i_sep");
    c.tunings_.max_rate_out_ = get("max_rate_out");
    c.tunings_.d_filter_Tf_ = get("d_filter_Tf");
    c.tunings_.conditional_integration_ = get("conditional_integration") != 0.0f;
    c.tunings_.thresh_i_resume_ = get("thresh_i_resume");
    c.tunings_.i_sep_hysteresis_ = get("i_sep_hysteresis") != 0.0f;
    c.tunings_.back_calculation_Tt_ = get("back_calculation_Tt");
    return c;
}

Snapshot image(const Config &config, const std::vector<float> &row, std::size_t start) {
    Snapshot s;
    s.configuration_ = config;
    s.history_ = {row[start], row[start+1], row[start+2], row[start+3], row[start+4], row[start+5] != 0.0f};
    s.state_ = {row[start+6], row[start+7], row[start+8], row[start+9], row[start+10], row[start+11]};
    s.status_ = {row[start+12] != 0.0f, row[start+13] != 0.0f, row[start+14] != 0.0f,
                 row[start+15] != 0.0f, row[start+16] != 0.0f, row[start+17] != 0.0f};
    s.input_fault_ = row[start+18] != 0.0f;
    return s;
}

Result next(PID &pid, const std::vector<float> &r) {
    Ports ports;
    ports.meas_dot_ = r[23] != 0.0f ? &r[22] : nullptr;
    ports.limit_pos_ = r[24] != 0.0f;
    ports.limit_neg_ = r[25] != 0.0f;
    ports.feedforward_ = r[26];
    ports.tracking_ = r[27] != 0.0f;
    ports.tracking_output_ = r[28];
    return pid.solve(r[19], r[20], r[21], &ports);
}

void invalid_images(const Snapshot &good, const Snapshot &after, const std::vector<float> &row) {
    auto reject = [&](const Snapshot &bad) {
        PID pid(good.configuration_, good.period_policy_);
        CHECK(pid.restore(good));
        CHECK(!pid.restore(bad));
        Snapshot fault = good;
        fault.input_fault_ = true;
        CHECK(same_image(pid.snapshot(), fault));
        CHECK(next(pid, row).error_ == Error::none);
        fault = after;
        fault.input_fault_ = true;
        CHECK(same_image(pid.snapshot(), fault));
    };
    auto bad = good;
    bad.version_ = Snapshot::version_supported + 1;
    reject(bad);
    for (float invalid : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(),
                          -std::numeric_limits<float>::infinity()}) {
        for (auto member : {&History::integral_, &History::error_previous_, &History::measure_previous_,
                            &History::output_derivative_, &History::output_previous_}) {
            bad = good;
            bad.history_.*member = invalid;
            reject(bad);
        }
        for (auto member : {&State::error_, &State::p_term_, &State::d_term_, &State::integral_, &State::output_, &State::ff_term_}) {
            bad = good;
            bad.state_.*member = invalid;
            reject(bad);
        }
        bad = good;
        bad.configuration_.gains_.kp_ = invalid;
        reject(bad);
        bad = good;
        bad.period_policy_.dt_fallback_ = invalid;
        reject(bad);
    }
    for (auto member : {&State::error_, &State::d_term_, &State::output_}) {
        bad = good;
        bad.state_.*member += 0.125f;
        reject(bad);
    }
    for (auto member : {&Tunings::thresh_i_sep_, &Tunings::max_rate_out_, &Tunings::d_filter_Tf_, &Tunings::back_calculation_Tt_}) {
        bad = good;
        bad.configuration_.tunings_.*member += 0.125f;
        reject(bad);
    }
    bad = good;
    bad.configuration_.limits_.out_range_.upper_ += 1.0f;
    reject(bad);
    bad = good;
    bad.configuration_.limits_.i_range_.lower_ -= 1.0f;
    reject(bad);
    bad = good;
    bad.configuration_.tunings_.conditional_integration_ = !bad.configuration_.tunings_.conditional_integration_;
    reject(bad);
    bad = good;
    bad.period_policy_.dt_min_ *= 2.0f;
    reject(bad);
    if (good.configuration_.limits_.i_range_.enabled_) {
        bad = good;
        bad.history_.integral_ = good.configuration_.limits_.i_range_.upper_ + 1.0f;
        reject(bad);
        bad = good;
        bad.state_.integral_ = good.configuration_.limits_.i_range_.upper_ + 1.0f;
        reject(bad);
    }
    if (good.configuration_.limits_.out_range_.enabled_) {
        bad = good;
        bad.state_.output_ = bad.history_.output_previous_ = good.configuration_.limits_.out_range_.upper_ + 1.0f;
        reject(bad);
    }
    if (!good.status_.tracking_) {
        bad = good;
        bad.history_.integral_frozen_ = !bad.status_.i_frozen_;
        reject(bad);
    } else {
        for (auto member : {&Status::i_frozen_, &Status::i_blocked_, &Status::i_saturated_, &Status::out_saturated_}) {
            bad = good;
            bad.status_.*member = true;
            reject(bad);
        }
    }
    if (good.configuration_.tunings_.conditional_integration_ && good.configuration_.tunings_.thresh_i_sep_ > 0.0f) {
        bad = good;
        bad.status_.tracking_ = false;
        bad.history_.integral_frozen_ = bad.status_.i_frozen_ = true;
        bad.status_.i_blocked_ = true;
        bad.status_.i_saturated_ = false;
        reject(bad);
    }
    // A frozen immutable zero must retain its sign as part of checkpoint identity.
    if (good.configuration_.tunings_.max_rate_out_ == 0.0f) {
        bad = good;
        bad.configuration_.tunings_.max_rate_out_ = std::copysign(0.0f, -bad.configuration_.tunings_.max_rate_out_ - 1.0f);
        reject(bad);
    }
}

void cached_injection(const Snapshot &good, const std::vector<float> &row) {
    if (good.configuration_.limits_.i_range_.enabled_
        && good.configuration_.limits_.i_range_.upper_ < 0.375f) { return; }
    PID original(good.configuration_), restored(good.configuration_);
    CHECK(original.restore(good));
    original.set_integral(0.375f);
    original.set_gains(Gains{1.5f, 2.0f, 0.25f});
    // Expected input image is external fixture plus prescribed lifecycle actions.
    // No test input is obtained by capturing the DUT's output or snapshot.
    Snapshot expected = good;
    expected.history_.integral_ = 0.375f;
    expected.configuration_.gains_ = {1.5f, 2.0f, 0.25f};
    CHECK(same_image(original.snapshot(), expected));
    CHECK(restored.restore(expected));
    CHECK(same_image(restored.snapshot(), expected));
    const auto a = next(original, row), b = next(restored, row);
    CHECK(a.error_ == b.error_ && a.value_ == b.value_);
    CHECK(same_image(original.snapshot(), restored.snapshot()));
    // Checkpoint binding includes nondefault period policy; gains are mutable.
    Snapshot custom = good;
    custom.period_policy_ = {0.0625f, 0.25f, 0.125f, PeriodAction::reject};
    custom.status_.dt_rejected_ = false;
    PID configured(custom.configuration_, custom.period_policy_);
    CHECK(configured.restore(custom));
    CHECK(same_image(configured.snapshot(), custom));
    Snapshot bad_policy = good;
    bad_policy.period_policy_.dt_fallback_ = std::numeric_limits<float>::infinity();
    PID invalid_policy(good.configuration_, bad_policy.period_policy_);
    CHECK(!invalid_policy.restore(bad_policy) && invalid_policy.input_fault());
    Config broken = good.configuration_;
    broken.gains_.kp_ = std::numeric_limits<float>::quiet_NaN();
    PID repaired(broken);
    CHECK(repaired.restore(good));
    CHECK(same_image(repaired.snapshot(), good));
    expected.input_fault_ = true;
    CHECK(restored.restore(expected) && restored.input_fault());
    expected.input_fault_ = false;
    CHECK(restored.restore(expected) && !restored.input_fault());
}

void replay(const char *path) {
    std::ifstream input(path);
    CHECK(input.good());
    std::map<std::string, float> params;
    std::string line;
    int records = 0;
    while (std::getline(input, line)) {
        if (line.rfind("# params: ", 0) == 0) {
            std::istringstream entries(line.substr(10));
            std::string entry;
            while (entries >> entry) {
                const auto split = entry.find('=');
                params[entry.substr(0, split)] = std::stof(entry.substr(split+1));
            }
        }
        if (line.empty() || line[0] == '#') { continue; }
        std::istringstream values(line);
        std::vector<float> row;
        float value;
        while (values >> value) { row.push_back(value); }
        CHECK(row.size() == 48);
        if (row.size() != 48) { continue; }
        for (float scalar : row) { CHECK(std::isfinite(scalar)); }
        const Config cfg = configuration(params);
        const Snapshot before = image(cfg, row, 0), after = image(cfg, row, 29);
        Config initial = cfg;
        initial.gains_ = {0.0f, 0.0f, 0.0f};
        PID pid(initial);
        CHECK(pid.restore(before));
        CHECK(same_image(pid.snapshot(), before));
        const auto result = next(pid, row);
        CHECK(result.error_ == Error::none && result.value_ == after.state_.output_);
        CHECK(same_image(pid.snapshot(), after));
        cached_injection(before, row);
        if (records < 3) { invalid_images(before, after, row); }
        ++records;
    }
    CHECK(records > 0);
}

int main(int argc, char **argv) {
    if (argc < 2) { return 2; }
    for (int index = 1; index < argc; ++index) { replay(argv[index]); }
    std::printf("PID snapshot: %d failures\n", failures);
    return failures ? 1 : 0;
}
