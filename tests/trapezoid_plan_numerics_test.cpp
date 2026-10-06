#include <planning/trapezoid/solver/check/plan_numerics.hpp>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

namespace tp = ctl::planning::trapezoid;

namespace {

struct PlanCase {
    const char *name;
    float value_start;
    float value_target;
    float rate_max;
    float accel_max;
    float rate_initial;
    tp::SolverError expected;
};

} // namespace

int main() {
    using Error = tp::SolverError;
    using Float = std::numeric_limits<float>;
    static_assert(Float::is_iec559 && Float::digits == 24, "Tests require IEEE-754 float32");
    const float maximum = Float::max();

    // Inputs are independent binary powers and IEEE-754 neighbors. All meet
    // the finite-input, positive-constraint and initial-rate prerequisites.
    // Expected error categories follow the analytic derivations below, not
    // DUT-generated data or an approximate numeric oracle; no tolerance is used.
    const PlanCase cases[] = {
        {"ordinary rest start", 0.0f, 1.0f, 2.0f, 1.0f, 0.0f, Error::none},
        {"positive initial rate", 0.0f, 1.0f, 2.0f, 1.0f, 1.0f, Error::none},
        {"negative initial rate", 0.0f, 1.0f, 2.0f, 1.0f, -1.0f, Error::none},
        {"negative target", 4.0f, -4.0f, 2.0f, 1.0f, 0.0f, Error::none},
        {"same target while moving", 0.0f, 0.0f, 2.0f, 1.0f, 1.0f, Error::none},
        // The stationary branch evaluates no square or acceleration formula.
        {"stationary extreme constraints", maximum, maximum, maximum, maximum, 0.0f, Error::none},
        {"stationary negative extreme", -maximum, -maximum, maximum, maximum, -0.0f, Error::none},
        {"stationary tiny constraints", 0.0f, 0.0f, Float::denorm_min(), Float::denorm_min(), 0.0f, Error::none},
        // +/-2*maximum is outside the finite float32 range.
        {"positive span overflow", -maximum, maximum, 1.0f, 1.0f, 0.0f, Error::numerical_failure},
        {"negative span overflow", maximum, -maximum, 1.0f, 1.0f, 0.0f, Error::numerical_failure},
        // (2^64)^2 = 2^128 overflows. The preceding float's square is below
        // maximum: (2^64-2^40)^2 < 2^128-2^104.
        {"maximum-rate square overflow", 0.0f, 1.0f, 0x1p64f, 1.0f, 0.0f, Error::numerical_failure},
        {"initial-rate square overflow", 0.0f, 1.0f, 0x1p64f, 1.0f, 0x1p64f, Error::numerical_failure},
        {"moving same target cannot skip squares", 0.0f, 0.0f, 0x1p64f, 1.0f, 1.0f, Error::numerical_failure},
        {"square finite neighbor", 0.0f, 1.0f, std::nextafter(0x1p64f, 0.0f), 0x1p126f, 0.0f, Error::none},
        // 2*2^127 = 2^128 overflows; twice the preceding float is maximum.
        {"acceleration denominator overflow", 0.0f, 1.0f, 1.0f, 0x1p127f, 0.0f, Error::numerical_failure},
        {"denominator finite neighbor", 0.0f, 1.0f, 1.0f, std::nextafter(0x1p127f, 0.0f), 0.0f, Error::none},
        // Minimum subnormal is 2^-149. (2^-74)^2/2 = 2^-149 is exact;
        // (2^-75)^2 = 2^-150 rounds to zero (nearest, ties to even).
        {"initial brake minimum subnormal", 0.0f, 1.0f, 1.0f, 1.0f, 0x1p-74f, Error::none},
        {"initial square underflow", 0.0f, 1.0f, 1.0f, 1.0f, 0x1p-75f, Error::numerical_failure},
        {"negative initial square underflow", 0.0f, 1.0f, 1.0f, 1.0f, -0x1p-75f, Error::numerical_failure},
        {"maximum brake minimum subnormal", 0.0f, 1.0f, 0x1p-74f, 1.0f, 0.0f, Error::none},
        {"maximum square underflow", 0.0f, 1.0f, 0x1p-75f, 1.0f, 0.0f, Error::numerical_failure},
        // Squaring is representable, but dividing 2^-148 by 4 rounds to zero.
        {"initial brake quotient underflow", 0.0f, 1.0f, 1.0f, 2.0f, 0x1p-74f, Error::numerical_failure},
        {"maximum brake quotient underflow", 0.0f, 1.0f, 0x1p-74f, 2.0f, 0.0f, Error::numerical_failure},
        {"maximum brake extreme quotient underflow", 0.0f, 1.0f, 0x1p-74f, 0x1p126f, 0.0f, Error::numerical_failure},
        // With accel=2^-149, denominator=2^-148, so 1/denominator=2^148.
        {"maximum brake quotient overflow", 0.0f, 1.0f, 1.0f, Float::denorm_min(), 0.0f, Error::numerical_failure},
        {"initial brake quotient overflow", 0.0f, 1.0f, 1.0f, Float::denorm_min(), 1.0f, Error::numerical_failure},
        // (2^63)^2=2^126. With accel=1/4, each span is 2^127, but their
        // sum 2^128 overflows. Starting at max rate makes accel span zero.
        {"full-rate span sum overflow", 0.0f, 1.0f, 0x1p63f, 0.25f, 0.0f, Error::numerical_failure},
        {"zero accel span at rate limit", 0.0f, 1.0f, 0x1p63f, 0.25f, 0x1p63f, Error::none},
        {"zero accel span at negative rate limit", 0.0f, 1.0f, 0x1p63f, 0.25f, -0x1p63f, Error::none},
        {"full-rate span finite sum", 0.0f, 1.0f, 0x1p63f, 0.5f, 0.0f, Error::none},
    };

    int failures = 0;
    for (const auto &entry : cases) {
        const tp::RateTrapezoidConstrains constraints{entry.rate_max, entry.accel_max};
        unsigned char before[sizeof(constraints)];
        std::memcpy(before, &constraints, sizeof(constraints));
        const auto actual = tp::check::validate_plan_base_numerics(
            entry.value_start, entry.value_target, constraints, entry.rate_initial);
        if (actual != entry.expected || std::memcmp(before, &constraints, sizeof(constraints)) != 0) {
            std::printf("FAIL %s (got %d, expected %d)\n", entry.name,
                        static_cast<int>(actual), static_cast<int>(entry.expected));
            ++failures;
        }
    }
    return failures == 0 ? 0 : 1;
}
