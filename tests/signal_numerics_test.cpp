#include <signal/lpf/solver/check/step.hpp>
#include <signal/ramp/solver/check/step.hpp>
#include <signal/deadzone/solver/check/input.hpp>
#include <cstdio>
#include <limits>

using Error = ctl::signal::SignalError;
using Float = std::numeric_limits<float>;

int main() {
    static_assert(Float::is_iec559 && Float::digits == 24);
    const float maximum = Float::max();
    const float infinity = Float::infinity();
    const float nan = Float::quiet_NaN();
    struct Case { const char *name; float config, input, previous, dt; Error expected; };
    // Analytic identities and exact binary exponent bounds; no approximate outputs.
    const Case lpf[] = {
        {"passthrough extremes", 0, maximum, -maximum, Float::denorm_min(), Error::none},
        {"signed zero configuration", -0.0f, 1, maximum, 1, Error::none},
        {"equal weights positive", 1, maximum, maximum, 1, Error::none},
        {"equal weights negative", 1, -maximum, -maximum, 1, Error::none},
        {"equal weights cancel", 1, maximum, -maximum, 1, Error::none},
        {"denominator overflow", maximum, 1, 1, maximum, Error::numerical_failure},
        {"denominator finite", 0x1p126f, 1, 1, 0x1p126f, Error::none},
        // Tiny alpha may round to zero; this check makes no precision promise.
        {"rounded coefficient zero", maximum, 1, 1, Float::denorm_min(), Error::none},
        {"subnormal denominator", Float::denorm_min(), 1, 1, Float::denorm_min(), Error::none},
        {"config negative", -1, 0, 0, 2, Error::invalid_configuration},
        {"negative config priority", -1, nan, nan, nan, Error::invalid_configuration},
        {"config infinity", infinity, 1, 1, 1, Error::invalid_configuration},
        {"input nan", 1, nan, 1, 1, Error::invalid_input},
        {"previous infinity", 1, 1, infinity, 1, Error::invalid_state},
        {"dt zero", 0, 1, 1, 0, Error::invalid_dt},
        {"dt negative", 1, 1, 1, -1, Error::invalid_dt},
        {"dt infinity", 1, 1, 1, infinity, Error::invalid_dt},
        {"priority config", nan, nan, nan, nan, Error::invalid_configuration},
        {"priority input", 1, nan, nan, nan, Error::invalid_input},
        {"priority state", 1, 1, nan, nan, Error::invalid_state},
    };
    const Case ramp[] = {
        {"zero freezes extreme", 0, -maximum, maximum, maximum, Error::none},
        {"negative zero freezes", -0.0f, maximum, -maximum, 1, Error::none},
        {"step overflow", maximum, 0, 0, 2, Error::numerical_failure},
        {"upper overflow", maximum, 0, maximum, 1, Error::numerical_failure},
        {"lower overflow", maximum, -1, -maximum, 1, Error::numerical_failure},
        {"lower overflow unused", maximum, 1, -maximum, 1, Error::none},
        // Equality enters the second condition: the lower bound is used.
        {"upper equality lower overflow", maximum, 0, -maximum, 1, Error::numerical_failure},
        {"finite upper boundary", 1, 1, 0, 1, Error::none},
        {"finite lower boundary", 1, -1, 0, 1, Error::none},
        {"interior", 2, 1, 0, 1, Error::none},
        {"positive limit", 1, maximum, 0, 1, Error::none},
        {"negative limit", 1, -maximum, 0, 1, Error::none},
        {"subnormal step", Float::denorm_min(), 1, 0, 1, Error::none},
        {"step rounds to zero", Float::denorm_min(), 1, 0, 0.5f, Error::none},
        {"config negative", -1, 0, 0, 1, Error::invalid_configuration},
        {"negative config priority", -1, nan, nan, nan, Error::invalid_configuration},
        {"config nan", nan, 1, 1, 1, Error::invalid_configuration},
        {"input infinity", 1, infinity, 1, 1, Error::invalid_input},
        {"previous nan", 1, 1, nan, 1, Error::invalid_state},
        {"dt negative zero", 1, 1, 1, -0.0f, Error::invalid_dt},
        {"dt nan", 1, 1, 1, nan, Error::invalid_dt},
    };
    int failures = 0;
    auto expect = [&](const char *name, Error actual, Error expected) {
        if (actual != expected) {
            std::printf("FAIL %s got %d expected %d\n", name,
                static_cast<int>(actual), static_cast<int>(expected));
            ++failures;
        }
    };
    for (const auto &entry : lpf) {
        expect(entry.name, ctl::signal::lpf::check::validate_step(entry.config, entry.input,
            entry.previous, entry.dt), entry.expected);
    }
    for (const auto &entry : ramp) {
        expect(entry.name, ctl::signal::ramp::check::validate_step(entry.config, entry.input,
            entry.previous, entry.dt), entry.expected);
    }
    // Independent domain classification for Deadzone, including negative range.
    struct Scalar { float value; bool finite; };
    const Scalar values[] = {{0, true}, {-0.0f, true}, {1, true}, {-1, true},
        {Float::denorm_min(), true}, {-Float::denorm_min(), true},
        {maximum, true}, {-maximum, true}, {infinity, false}, {-infinity, false}, {nan, false}};
    for (const auto &range : values) {
        for (const auto &error : values) {
            expect("deadzone finite domain", ctl::signal::deadzone::check::validate_request(range.value, error.value),
                !range.finite ? Error::invalid_configuration : !error.finite ? Error::invalid_input : Error::none);
        }
    }
    return failures == 0 ? 0 : 1;
}
