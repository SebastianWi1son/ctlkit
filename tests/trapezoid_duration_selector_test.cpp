// Exercise the internal numeric interface without including a .cpp.
#include <planning/trapezoid/core/math/numerics.hpp>
#include "planning/trapezoid/solver/trapezoid_solver.hpp"

#include <algorithm>
#include <cstdio>
#include <initializer_list>

namespace tp = ctl::planning::trapezoid;

int failures = 0;
#define CHECK(x) do { if (!(x)) { std::printf("FAIL %s\n", #x); ++failures; } } while (0)

int main() {
    using Float = std::numeric_limits<float>;
    const float thresholds[] = {
        0.0f, Float::denorm_min(), 0x1p-148f, 0x1.fffffcp-127f,
        Float::min(), 0x1.000002p-126f, 0x1p-30f, 0.1f, 0.3f,
        1.0f, 0x1.000002p+0f, 30.0f, 0x1p+64f, Float::max()
    };
    unsigned pairs = 0, largest_calls = 0;
    for (float upper : thresholds) {
        for (float threshold : thresholds) {
            ++pairs;
            unsigned calls = 0;
            const auto accepts = [&](float time) {
                ++calls;
                return time <= threshold;
            };
            float selected = -1.0f;
            CHECK(tp::detail::numerics::select_bounded_duration(upper, accepts, selected));
            // Analytic maximum of {t | 0 <= t <= upper && t <= threshold}
            // is min(upper, threshold); exact input identity, zero tolerance.
            CHECK(selected == std::min(upper, threshold));
            CHECK(calls <= 33); // 2 boundary evaluations plus <=31 halvings.
            if (upper <= threshold) { CHECK(calls == 1); }
            largest_calls = std::max(largest_calls, calls);
        }
    }
    // Rejection must leave the caller's output unchanged. The predicate below
    // defines an empty admissible set; expected failure is a contract property.
    float selected = -1.0f;
    unsigned calls = 0;
    CHECK(!tp::detail::numerics::select_bounded_duration(1.0f, [&](float) { ++calls; return false; }, selected));
    CHECK(selected == -1.0f && calls == 2);
    for (float upper : {-1.0f, Float::infinity(), Float::quiet_NaN()}) {
        calls = 0;
        CHECK(!tp::detail::numerics::select_bounded_duration(upper, [&](float) { ++calls; return true; }, selected));
        CHECK(selected == -1.0f && calls == 0);
    }
    calls = 0;
    CHECK(tp::detail::numerics::select_bounded_duration(-0.0f, [&](float t) { ++calls; return t == 0; }, selected));
    CHECK(selected == 0 && calls == 1);

    // No positive representable acceleration time: the smallest positive t is
    // 2^-149, a=(2-2^-23)*2^127, hence a*t=(2-2^-23)*2^-22 > vmax=2^-22.
    // Binary32 cannot express any positive t with a*t<=vmax. No default plan.
    tp::RateTrapezoidSolver solver({0x1p-22f, Float::max()});
    CHECK(solver.initialize(0) == tp::SolverError::none);
    const auto failed = solver.solve(Float::denorm_min(), Float::denorm_min());
    CHECK(failed.error_ == tp::SolverError::numerical_failure);
    CHECK(solver.get_state().value_ == 0 && solver.get_state().rate_ == 0);
    const auto recovered = solver.solve(0, 1);
    CHECK(recovered.error_ == tp::SolverError::none && recovered.finished_);
    CHECK(recovered.state_.value_ == 0 && recovered.state_.rate_ == 0);

    std::printf("selector pairs=%u failures=%d maximum_predicate_calls=%u (<=33), search_rounds<=31\n",
        pairs,failures,largest_calls);
    return failures ? 1 : 0;
}
