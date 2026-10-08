#include <planning/smooth_planner/solver/check/checks.hpp>
#include <cstdio>
#include <cstring>
#include <limits>

namespace sm = ctl::planning::smooth_planner;
namespace sc = sm::check;
using Error = ctl::signal::SignalError;
using Float = std::numeric_limits<float>;

int main() {
    static_assert(Float::is_iec559 && Float::digits == 24);
    const float maximum = Float::max();
    const float nan = Float::quiet_NaN();
    const float infinity = Float::infinity();
    struct Scalar { float value; bool finite; };
    const Scalar values[] = {{0, true}, {-0.0f, true}, {1, true}, {-1, true},
        {Float::denorm_min(), true}, {-Float::denorm_min(), true},
        {maximum, true}, {-maximum, true}, {infinity, false}, {-infinity, false}, {nan, false}};
    int failures = 0;
    auto expect = [&](const char *name, Error actual, Error expected) {
        if (actual != expected) {
            std::printf("FAIL %s got %d expected %d\n", name,
                static_cast<int>(actual), static_cast<int>(expected));
            ++failures;
        }
    };
    // Independent IEEE classifications: exact categories, no numerical tolerance.
    for (const auto &rate : values) {
        for (const auto &time : values) {
            expect("configuration finite only", sc::validate_configuration_finite(rate.value, time.value),
                rate.finite && time.finite ? Error::none : Error::invalid_configuration);
        }
    }
    for (const auto &ramp : values) {
        for (const auto &first : values) {
            for (const auto &second : values) {
                const sm::StageValues state{ramp.value, first.value, second.value};
                unsigned char before[sizeof(state)];
                std::memcpy(before, &state, sizeof(state));
                const bool finite = ramp.finite && first.finite && second.finite;
                expect("all previous stages", sc::validate_state(state), finite ? Error::none : Error::invalid_state);
                expect("all candidate stages", sc::validate_candidate(state), finite ? Error::none : Error::numerical_failure);
                if (std::memcmp(before, &state, sizeof(state)) != 0) { ++failures; }
            }
        }
    }
    struct Case {
        const char *name;
        float rate_max, time_constant, value_command, dt;
        sm::StageValues previous, candidate;
        Error expected;
    };
    // Candidate values are prescribed independently; no component calc is used.
    // Zero values for ordinary seeds are exact. Contrived extreme seeds classify
    // arithmetic safety and intentionally do not claim candidate provenance.
    const Case cases[] = {
        {"zero modes", 0, 0, 1, 1, {0,0,0}, {0,0,0}, Error::none},
        {"ordinary step", 1, 1, 0, 1, {0,0,0}, {0,0,0}, Error::none},
        {"rounding allowed", Float::denorm_min(), maximum, 0, Float::denorm_min(), {0,0,0}, {0,0,0}, Error::none},
        {"rate config", nan, 1, 0, 1, {0,0,0}, {0,0,0}, Error::invalid_configuration},
        {"time config", 1, infinity, 0, 1, {0,0,0}, {0,0,0}, Error::invalid_configuration},
        {"input", 1, 1, nan, 1, {0,0,0}, {0,0,0}, Error::invalid_input},
        {"previous ramp", 1, 1, 0, 1, {nan,0,0}, {0,0,0}, Error::invalid_state},
        {"previous first", 1, 1, 0, 1, {0,infinity,0}, {0,0,0}, Error::invalid_state},
        {"previous second", 1, 1, 0, 1, {0,0,-infinity}, {0,0,0}, Error::invalid_state},
        {"dt", 1, 1, 0, 0, {0,0,0}, {0,0,0}, Error::invalid_dt},
        {"candidate ramp", 1, 1, 0, 1, {0,0,0}, {nan,0,0}, Error::numerical_failure},
        {"candidate first", 1, 1, 0, 1, {0,0,0}, {0,infinity,0}, Error::numerical_failure},
        {"candidate second", 1, 1, 0, 1, {0,0,0}, {0,0,-infinity}, Error::numerical_failure},
        // max+max overflows Ramp upper even though proposed output is finite.
        {"ramp numerics", maximum, 1, 0, 1, {maximum,0,0}, {0,0,0}, Error::numerical_failure},
        // max+max overflows the shared LPF denominator.
        {"filter numerics", 0, maximum, 0, maximum, {0,0,0}, {0,0,0}, Error::numerical_failure},
        {"unused ramp lower", maximum, 0, 1, 1, {-maximum,0,0}, {0,0,0}, Error::none},
        {"priority config", nan, nan, nan, nan, {nan,nan,nan}, {nan,nan,nan}, Error::invalid_configuration},
        {"priority input", 1, 1, nan, nan, {nan,nan,nan}, {nan,nan,nan}, Error::invalid_input},
        {"priority state", 1, 1, 0, nan, {nan,nan,nan}, {nan,nan,nan}, Error::invalid_state},
        {"priority dt", 1, 1, 0, nan, {0,0,0}, {nan,nan,nan}, Error::invalid_dt},
    };
    for (const auto &entry : cases) {
        unsigned char before_previous[sizeof(entry.previous)];
        unsigned char before_candidate[sizeof(entry.candidate)];
        std::memcpy(before_previous, &entry.previous, sizeof(entry.previous));
        std::memcpy(before_candidate, &entry.candidate, sizeof(entry.candidate));
        expect(entry.name, sc::validate_step_numerics(entry.rate_max, entry.time_constant,
            entry.value_command, entry.dt, entry.previous, entry.candidate), entry.expected);
        if (std::memcmp(before_previous, &entry.previous, sizeof(entry.previous)) != 0
            || std::memcmp(before_candidate, &entry.candidate, sizeof(entry.candidate)) != 0) { ++failures; }
    }
    return failures == 0 ? 0 : 1;
}
