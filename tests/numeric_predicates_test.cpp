#include <common/numeric_predicates.hpp>
#include <cstdio>
#include <limits>

int main() {
    using Float = std::numeric_limits<float>;
    static_assert(Float::is_iec559 && Float::digits == 24);
    struct Case { float value; bool finite; };
    // IEEE-754 value classes are prescribed independently; no approximate outputs.
    const Case cases[] = {{0, true}, {-0.0f, true}, {1, true}, {-1, true},
        {Float::denorm_min(), true}, {-Float::denorm_min(), true},
        {Float::min(), true}, {-Float::min(), true},
        {Float::max(), true}, {-Float::max(), true},
        {Float::infinity(), false}, {-Float::infinity(), false}, {Float::quiet_NaN(), false}};
    int failures = 0;
    // Both canonical and compatibility names follow the same value-class contract.
    for (const auto &entry : cases) {
        if (ctl::common::is_finite(entry.value) != entry.finite
            || ctl::shared::is_finite(entry.value) != entry.finite) {
            std::puts("FAIL independent finite classification");
            ++failures;
        }
    }
    return failures == 0 ? 0 : 1;
}
