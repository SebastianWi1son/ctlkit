#include <planning/trapezoid/solver/check/evaluate_numerics.hpp>
#include <planning/trapezoid/solver/check/profile.hpp>
#include <cstdio>
#include <cstring>
#include <limits>

namespace tp = ctl::planning::trapezoid;
using Error = tp::SolverError;
using Float = std::numeric_limits<float>;

int main() {
    static_assert(Float::is_iec559 && Float::digits == 24);
    const float maximum = Float::max();
    const float infinity = Float::infinity();
    const float nan = Float::quiet_NaN();
    struct Case { const char *name; tp::ReferenceState reference; float elapsed; Error expected; };
    // Exact zero identities and binary32 exponent bounds classify results.
    // These references/times are prescribed independently of core/check outputs.
    const Case cases[] = {
        {"zero time extreme reference", {maximum, maximum, maximum}, 0, Error::none},
        {"signed zero time", {-maximum, -maximum, -maximum}, -0.0f, Error::none},
        {"constant value extreme time", {1, 0, 0}, maximum, Error::none},
        {"constant rate extreme time", {0, 1, 0}, maximum, Error::none},
        {"cancellation finite", {-0x1p127f, 0x1p127f, 0}, 1, Error::none},
        {"negative elapsed", {0, 1, 1}, -Float::denorm_min(), Error::numerical_failure},
        {"nan elapsed", {0, 1, 1}, nan, Error::numerical_failure},
        {"infinite elapsed", {0, 1, 1}, infinity, Error::numerical_failure},
        {"nan value", {nan, 0, 0}, 0, Error::numerical_failure},
        {"infinite rate", {0, infinity, 0}, 0, Error::numerical_failure},
        {"infinite accel", {0, 0, -infinity}, 0, Error::numerical_failure},
        {"rate span overflow", {0, maximum, 0}, 2, Error::numerical_failure},
        {"negative rate span overflow", {0, -maximum, 0}, 2, Error::numerical_failure},
        // half*a*t reaches 1.5*max, then products cannot be represented.
        {"first acceleration product overflow", {0, 0, maximum}, 3, Error::numerical_failure},
        // half*a*t is max, but the second multiplication overflows.
        {"second acceleration product overflow", {0, 0, maximum}, 2, Error::numerical_failure},
        // Rate sum 2^128 overflows although span is 1.5*2^127 (finite).
        {"final rate overflow", {0, 0x1p127f, 0x1p127f}, 1, Error::numerical_failure},
        {"negative final rate overflow", {0, -0x1p127f, -0x1p127f}, 1, Error::numerical_failure},
        {"final value overflow", {maximum, maximum, 0}, 1, Error::numerical_failure},
        {"negative final value overflow", {-maximum, -maximum, 0}, 1, Error::numerical_failure},
        // Positive product overflow must not be rescued by mathematical cancellation.
        {"unrepresentable canceling terms", {0, maximum, -maximum}, 2, Error::numerical_failure},
        // Ordinary underflow is permitted: acceleration zero at this scale is
        // a rounded evaluation, unlike a zero radicand in a moving plan.
        {"subnormal evaluation", {0, Float::denorm_min(), Float::denorm_min()}, 0.5f, Error::none},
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
        const tp::Phase phase{entry.reference, 1};
        unsigned char before[sizeof(phase)];
        std::memcpy(before, &phase, sizeof(phase));
        expect(entry.name, tp::check::validate_phase_evaluation_numerics(phase,
            entry.elapsed), entry.expected);
        tp::ReferenceState output{3, 4, 5};
        const auto output_before = output;
        expect(entry.name, tp::check::validate_phase_evaluation_numerics(phase,
            entry.elapsed, &output), entry.expected);
        if (entry.expected != Error::none
            && std::memcmp(&output, &output_before, sizeof(output)) != 0) { ++failures; }
        if (entry.expected == Error::none && entry.elapsed == 0.0f
            && std::memcmp(&output, &entry.reference, sizeof(output)) != 0) { ++failures; }
        if (std::memcmp(before, &phase, sizeof(phase)) != 0) { ++failures; }
    }
    // Deliberately structural-only profiles: check selection, unused phases,
    // local time subtraction and terminal hold without assuming continuity.
    const tp::Phase safe{{0, 0, 0}, 1};
    const tp::Phase unsafe{{maximum, maximum, 0}, 1};
    for (unsigned int index = 0; index < 3; ++index) {
        tp::RateTrapezoidProfile profile{};
        profile.target_ = 1;
        profile.duration_ = 3;
        for (auto &phase : profile.phase_) { phase = safe; }
        profile.phase_[index] = unsafe;
        expect("structure prerequisite", tp::check::validate_profile_structure(profile), Error::none);
        unsigned char before[sizeof(profile)];
        std::memcpy(before, &profile, sizeof(profile));
        for (unsigned int selected = 0; selected < 3; ++selected) {
            // At local time zero, even extreme stored value+rate is representable.
            expect("boundary selects new phase", tp::check::validate_profile_evaluation_numerics(profile,
                static_cast<float>(selected)), Error::none);
            expect("phase selection at local one half", tp::check::validate_profile_evaluation_numerics(profile,
                static_cast<float>(selected) + 0.5f), selected == index ? Error::numerical_failure : Error::none);
        }
        expect("terminal bypass", tp::check::validate_profile_evaluation_numerics(profile, 3), Error::none);
        expect("late terminal bypass", tp::check::validate_profile_evaluation_numerics(profile, maximum), Error::none);
        expect("invalid elapsed before terminal", tp::check::validate_profile_evaluation_numerics(profile, infinity), Error::numerical_failure);
        expect("negative profile time", tp::check::validate_profile_evaluation_numerics(profile, -1), Error::numerical_failure);
        if (std::memcmp(before, &profile, sizeof(profile)) != 0) { ++failures; }
    }
    const tp::RateTrapezoidProfile stationary{};
    expect("zero duration terminal", tp::check::validate_profile_evaluation_numerics(stationary, 0), Error::none);
    tp::RateTrapezoidProfile skipped{};
    skipped.duration_ = 1;
    skipped.phase_[2] = unsafe;
    expect("zero phases skipped", tp::check::validate_profile_evaluation_numerics(skipped, 0.5f), Error::numerical_failure);
    // The zero-local-time query must deliver the stored bit pattern, including
    // signed zeros. This is an identity from the query contract, not a tolerance.
    tp::RateTrapezoidProfile signed_zero{};
    signed_zero.duration_ = 1;
    signed_zero.phase_[0] = {{-0.0f, -0.0f, 0.0f}, 1};
    tp::ReferenceState output{3, 4, 5};
    expect("signed zero output", tp::check::validate_profile_evaluation_numerics(signed_zero,
        0, &output), Error::none);
    if (std::memcmp(&output, &signed_zero.phase_[0].phase_start_, sizeof(output)) != 0) { ++failures; }
    signed_zero.target_ = 7;
    expect("terminal checked output", tp::check::validate_profile_evaluation_numerics(signed_zero,
        1, &output), Error::none);
    if (output.value_ != signed_zero.target_ || output.rate_ != 0 || output.accel_ != 0) { ++failures; }
    return failures == 0 ? 0 : 1;
}
