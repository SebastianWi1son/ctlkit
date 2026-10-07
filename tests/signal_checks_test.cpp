#include <signal/shared/input_checks.hpp>
#include <cstdio>
#include <limits>

namespace sc = ctl::signal::check;
using Error = ctl::signal::SignalError;

int main() {
    using Float = std::numeric_limits<float>;
    static_assert(Float::is_iec559 && Float::digits == 24);
    struct Case { float value; bool finite; bool positive; };
    // IEEE-754 classifications, not numerical outputs; finite signs are deliberate.
    const Case cases[] = {
        {0, true, false}, {-0.0f, true, false}, {1, true, true}, {-1, true, false},
        {Float::denorm_min(), true, true}, {-Float::denorm_min(), true, false},
        {Float::min(), true, true}, {-Float::min(), true, false},
        {Float::max(), true, true}, {-Float::max(), true, false},
        {Float::infinity(), false, false}, {-Float::infinity(), false, false},
        {Float::quiet_NaN(), false, false},
    };
    int failures = 0;
    auto expect = [&](const char *name, Error actual, Error expected) {
        if (actual != expected) {
            std::printf("FAIL %s got %d expected %d\n", name,
                static_cast<int>(actual), static_cast<int>(expected));
            ++failures;
        }
    };
    for (const auto &entry : cases) {
        expect("configuration finite", sc::validate_configuration_finite(entry.value),
            entry.finite ? Error::none : Error::invalid_configuration);
        expect("input finite", sc::validate_input(entry.value),
            entry.finite ? Error::none : Error::invalid_input);
        expect("state finite", sc::validate_state(entry.value),
            entry.finite ? Error::none : Error::invalid_state);
        expect("dt", sc::validate_dt(entry.value), entry.positive ? Error::none : Error::invalid_dt);
        expect("output finite", sc::validate_output(entry.value),
            entry.finite ? Error::none : Error::numerical_failure);
    }
    return failures == 0 ? 0 : 1;
}
