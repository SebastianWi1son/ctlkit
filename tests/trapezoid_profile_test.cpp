#include <planning/trapezoid/solver/check/profile.hpp>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <limits>

namespace tp = ctl::planning::trapezoid;

namespace {

int failures = 0;

void verify(const tp::RateTrapezoidProfile &profile, tp::SolverError expected, const char *name) {
    unsigned char before[sizeof(profile)];
    std::memcpy(before, &profile, sizeof(profile));
    const auto actual = tp::check::validate_profile_structure(profile);
    if (actual != expected || std::memcmp(before, &profile, sizeof(profile)) != 0) {
        std::printf("FAIL %s (got %d, expected %d)\n", name,
                    static_cast<int>(actual), static_cast<int>(expected));
        ++failures;
    }
}

} // namespace

int main() {
    using Error = tp::SolverError;
    using Float = std::numeric_limits<float>;
    static_assert(Float::is_iec559 && Float::digits == 24, "Tests require IEEE-754 float32");
    const float infinity = Float::infinity();
    const float nan = Float::quiet_NaN();

    // All profiles are independently prescribed; neither Planner nor its
    // helpers generate test input. Expected errors are contract predicates,
    // not approximate numeric results; no tolerance or numeric oracle is used.
    // With accel=1 and durations 1,2,1, exact rate-area integration gives
    // spans 1/2,2,1/2; phase starts are 0,1/2,5/2, target=3, duration=4.
    const tp::RateTrapezoidProfile cruise{
        {{{0.0f, 0.0f, 1.0f}, 1.0f},
         {{0.5f, 1.0f, 0.0f}, 2.0f},
         {{2.5f, 1.0f, -1.0f}, 1.0f}},
        3.0f, 4.0f
    };
    verify(cruise, Error::none, "prescribed cruise");

    // Removing the cruise gives durations 1,0,1, span=1 and duration=2.
    const tp::RateTrapezoidProfile triangle{
        {{{0.0f, 0.0f, 1.0f}, 1.0f},
         {{0.5f, 1.0f, 0.0f}, 0.0f},
         {{0.5f, 1.0f, -1.0f}, 1.0f}},
        1.0f, 2.0f
    };
    verify(triangle, Error::none, "zero cruise is allowed");
    verify(tp::RateTrapezoidProfile{}, Error::none, "zero profile is allowed");

    auto stationary = tp::RateTrapezoidProfile{};
    stationary.target_ = -4.0f;
    stationary.duration_ = -0.0f;
    for (auto &phase : stationary.phase_) {
        phase.phase_start_.value_ = -4.0f;
        phase.duration_ = -0.0f;
    }
    verify(stationary, Error::none, "stationary profile and signed zero");

    for (float invalid : {nan, infinity, -infinity}) {
        auto candidate = cruise;
        candidate.target_ = invalid;
        verify(candidate, Error::numerical_failure, "non-finite target");
        candidate = cruise;
        candidate.duration_ = invalid;
        verify(candidate, Error::numerical_failure, "non-finite total duration");
        for (unsigned int i = 0; i < 3; ++i) {
            candidate = cruise;
            candidate.phase_[i].phase_start_.value_ = invalid;
            verify(candidate, Error::numerical_failure, "non-finite phase value");
            candidate = cruise;
            candidate.phase_[i].phase_start_.rate_ = invalid;
            verify(candidate, Error::numerical_failure, "non-finite phase rate");
            candidate = cruise;
            candidate.phase_[i].phase_start_.accel_ = invalid;
            verify(candidate, Error::numerical_failure, "non-finite phase accel");
            candidate = cruise;
            candidate.phase_[i].duration_ = invalid;
            verify(candidate, Error::numerical_failure, "non-finite phase duration");
        }
    }

    for (float negative : {-1.0f, -Float::denorm_min()}) {
        auto candidate = cruise;
        candidate.duration_ = negative;
        verify(candidate, Error::numerical_failure, "negative total duration");
    }
    // Replacing each duration in 1,2,1 by -1 gives exact sums 2,1,2.
    // Matching the sum isolates the nonnegative-phase requirement.
    const float negative_sums[] = {2.0f, 1.0f, 2.0f};
    for (unsigned int i = 0; i < 3; ++i) {
        auto candidate = cruise;
        candidate.phase_[i].duration_ = -1.0f;
        candidate.duration_ = negative_sums[i];
        verify(candidate, Error::numerical_failure, "negative phase with matching total");
    }
    auto candidate = triangle;
    candidate.phase_[1].duration_ = -Float::denorm_min();
    verify(candidate, Error::numerical_failure, "smallest negative duration is not clamped");

    for (float mismatch : {0.0f, 3.0f, 5.0f,
                           std::nextafter(4.0f, 0.0f), std::nextafter(4.0f, infinity)}) {
        candidate = cruise;
        candidate.duration_ = mismatch;
        verify(candidate, Error::numerical_failure, "total mismatch, including adjacent floats");
    }

    candidate = tp::RateTrapezoidProfile{};
    candidate.phase_[0].duration_ = Float::max();
    candidate.phase_[1].duration_ = Float::max();
    candidate.duration_ = Float::max();
    verify(candidate, Error::numerical_failure, "finite phases with overflowing sum");

    // Structural validity does not promise physical continuity or bounds.
    for (float finite : {-Float::max(), Float::max(), -Float::denorm_min(), Float::denorm_min()}) {
        candidate = cruise;
        candidate.target_ = finite;
        for (auto &phase : candidate.phase_) {
            phase.phase_start_ = {finite, finite, finite};
        }
        verify(candidate, Error::none, "finite reference extremes are structurally accepted");
    }
    candidate = tp::RateTrapezoidProfile{};
    candidate.phase_[0].duration_ = Float::denorm_min();
    candidate.duration_ = Float::denorm_min();
    verify(candidate, Error::none, "positive subnormal duration");

    // float32 has 24 significant binary digits. Each left-to-right addition
    // of 1 to 2^24 is a ties-to-even rounding back to 2^24. Grouping 1+1 first
    // instead gives the next representable float, 2^24+2.
    candidate = tp::RateTrapezoidProfile{};
    candidate.phase_[0].duration_ = 0x1p24f;
    candidate.phase_[1].duration_ = 1.0f;
    candidate.phase_[2].duration_ = 1.0f;
    candidate.duration_ = 0x1p24f;
    verify(candidate, Error::none, "total uses prescribed float addition order");
    candidate.duration_ = std::nextafter(0x1p24f, infinity);
    verify(candidate, Error::numerical_failure, "alternate summation order is rejected");

    return failures == 0 ? 0 : 1;
}
