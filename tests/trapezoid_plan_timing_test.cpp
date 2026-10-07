#include <planning/trapezoid/solver/check/plan_numerics.hpp>
#include <cstdio>
#include <cstring>
#include <limits>

namespace tp = ctl::planning::trapezoid;
using Error = tp::SolverError;

int main() {
    using Float = std::numeric_limits<float>;
    static_assert(Float::is_iec559 && Float::digits == 24);
    struct Case {
        const char *name;
        float value_start, value_target, rate_max, accel_max, rate_initial;
        Error expected;
    };
    // Classification from exact binary rational spans and exponent bounds;
    // no Planner-generated inputs, numerical expected outputs or tolerance.
    const Case cases[] = {
        {"stationary skips unused extremes", 1, 1, Float::max(), Float::max(), 0, Error::none},
        // With a=1 and vmax=2, full-rate span=4 from rest.
        {"triangle positive", 0, 1, 2, 1, 0, Error::none},
        {"triangle negative", 0, -1, 2, 1, 0, Error::none},
        {"cruise equality", 0, 4, 2, 1, 0, Error::none},
        {"cruise positive", 0, 8, 2, 1, 0, Error::none},
        {"cruise negative", 0, -8, 2, 1, 0, Error::none},
        {"away from target", 0, -1, 2, 1, 1, Error::none},
        {"same target moving", 0, 0, 2, 1, 1, Error::none},
        {"same target moving negative", 0, 0, 2, 1, -1, Error::none},
        // Natural stop at +/-1/2. One direction has peak=0; the other
        // has acceleration time zero. Both must be accepted.
        {"stop positive", 0, 0.5f, 2, 1, 1, Error::none},
        {"stop negative", 0, -0.5f, 2, 1, -1, Error::none},
        {"shifted stop", 4, 4.5f, 2, 1, 1, Error::none},
        // Product 2^-149 * 1/4 ties to zero despite valid base numerics.
        {"radicand underflow", 0, Float::denorm_min(), 1, 0.25f, 0, Error::numerical_failure},
        {"radicand negative-direction underflow", 0, -Float::denorm_min(), 1, 0.25f, 0, Error::numerical_failure},
        // r=-2^-73,a=1/4: brake=16 subnormal units; target=-15 units.
        // span_peak is one unit and its product ties to zero while the
        // acceleration time remains positive, so total-time checks cannot mask it.
        {"moving radicand underflow", 0, -0x1.ep-146f, 1, 0.25f, -0x1p-73f, Error::numerical_failure},
        // At a=2^-149,vmax=2^-20, full-rate span=2^109, brake time=2^129.
        {"moving same target duration overflow", 0, 0, 0x1p-20f, Float::denorm_min(), 0x1p-20f, Error::numerical_failure},
        {"phase duration overflow", 0, 0x1p110f, 0x1p-20f, Float::denorm_min(), 0, Error::numerical_failure},
        // Cruise span ~2^127 / 2^-10 exceeds binary32 even though base is safe.
        {"cruise duration overflow", 0, 0x1p127f, 0x1p-10f, 1, 0, Error::numerical_failure},
        // vmax=1,a=2^-127, span=2^127: accel and brake are each 2^127,
        // all phase durations finite but their sum overflows.
        {"total duration overflow", 0, 0x1p127f, 1, 0x1p-127f, 0, Error::numerical_failure},
        {"finite long duration", 0, 0x1p125f, 1, 0x1p-125f, 0, Error::none},
        // Exact D=-5*2^-28: a representable crossing/return trajectory.
        {"natural stop rounding repaired", 0, 0x1.8f9c18p-7f, 2, 41, 1, Error::none},
        {"natural stop mirror repaired", 0, -0x1.8f9c18p-7f, 2, 41, -1, Error::none},
        // Rounded target-start is 1/2, but exact D=-2^-27.
        {"subtraction tail repaired", 0x1p-27f, 0.5f, 2, 1, 1, Error::none},
    };
    int failures = 0;
    for (const auto &entry : cases) {
        const tp::RateTrapezoidConstrains constraints{entry.rate_max, entry.accel_max};
        unsigned char before[sizeof(constraints)];
        std::memcpy(before, &constraints, sizeof(constraints));
        const auto base = tp::check::validate_plan_base_numerics(entry.value_start,
            entry.value_target, constraints, entry.rate_initial);
        const auto actual = tp::check::validate_plan_timing_numerics(entry.value_start,
            entry.value_target, constraints, entry.rate_initial);
        if (base != Error::none || actual != entry.expected
            || std::memcmp(before, &constraints, sizeof(constraints)) != 0) {
            std::printf("FAIL %s (base %d, got %d, expected %d)\n", entry.name,
                static_cast<int>(base), static_cast<int>(actual), static_cast<int>(entry.expected));
            ++failures;
        }
    }
    return failures == 0 ? 0 : 1;
}
