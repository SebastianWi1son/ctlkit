#include <planning/trapezoid/solver/check/evaluate.hpp>

#include <cstdio>
#include <cstring>
#include <limits>

namespace tp = ctl::planning::trapezoid;

namespace {

int failures = 0;

void check(bool condition, const char *name) {
    if (!condition) {
        std::printf("FAIL %s\n", name);
        ++failures;
    }
}

struct ScalarCase {
    float value;
    bool finite;
    bool elapsed_accepted;
};

} // namespace

int main() {
    using Error = tp::SolverError;
    using Float = std::numeric_limits<float>;
    static_assert(Float::is_iec559 && Float::digits == 24, "Tests require IEEE-754 float32");

    // Inputs are independently classified from IEEE-754 and the contract.
    // No Planner, evaluator or DUT output generates inputs or expected errors.
    // These predicate checks use no approximate numeric oracle or tolerance.
    const ScalarCase cases[] = {
        {-Float::max(), true, false},
        {-1.0f, true, false},
        {-Float::denorm_min(), true, false},
        {-0.0f, true, true},
        {0.0f, true, true},
        {Float::denorm_min(), true, true},
        {Float::min(), true, true},
        {1.0f, true, true},
        {Float::max(), true, true},
        {-Float::infinity(), false, false},
        {Float::infinity(), false, false},
        {Float::quiet_NaN(), false, false},
    };

    for (const auto &elapsed : cases) {
        const auto expected = elapsed.elapsed_accepted ? Error::none : Error::numerical_failure;
        check(tp::check::validate_elapsed(elapsed.value) == expected, "elapsed classification");
    }

    // Full Cartesian coverage keeps simultaneous non-finite fields from
    // accidentally bypassing rejection. Finite signs/magnitudes are allowed.
    for (const auto &value : cases) {
        for (const auto &rate : cases) {
            for (const auto &accel : cases) {
                const tp::ReferenceState reference{value.value, rate.value, accel.value};
                unsigned char before[sizeof(reference)];
                std::memcpy(before, &reference, sizeof(reference));
                const auto expected = value.finite && rate.finite && accel.finite
                    ? Error::none : Error::numerical_failure;
                check(tp::check::validate_reference(reference) == expected, "reference classification");
                check(std::memcmp(before, &reference, sizeof(reference)) == 0,
                      "reference unchanged, including NaN and signed zero");
            }
        }
    }
    return failures == 0 ? 0 : 1;
}
