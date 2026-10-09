#pragma once

// Test-only overlay: the real checked evaluation is defined above this header
// as validate_profile_evaluation_numerics_reference. No production hook.
namespace ctl::planning::trapezoid::check {
inline SolverError validate_profile_evaluation_numerics(const RateTrapezoidProfile &profile,
    float elapsed, ReferenceState *output) {
    ReferenceState reference;
    const auto error = validate_profile_evaluation_numerics_reference(profile, elapsed, &reference);
#if FAULT_KIND == 9 || FAULT_KIND == 10
    if (profile.target_ == 4 && elapsed == 1.25f) {
        if (output) { *output = {0, FAULT_KIND == 9 ? 0.0f : 3.0f, 0}; }
        return FAULT_KIND == 9 ? SolverError::numerical_failure : SolverError::none;
    }
#endif
    if (profile.target_ == 2) {
#if FAULT_KIND == 0
        reference = {std::numeric_limits<float>::quiet_NaN(), 0, 0};
#elif FAULT_KIND == 1
        reference = {0, 3, 0}; // rate > configured 2.
#elif FAULT_KIND == 2
        reference = {0, 0, 2}; // accel > configured 1.
#elif FAULT_KIND == 6
        reference = {0, std::numeric_limits<float>::quiet_NaN(), 0};
#elif FAULT_KIND == 7
        reference = {0, 0, std::numeric_limits<float>::quiet_NaN()};
#else
        reference = {0, 0, 0};
#endif
    }
    if (output) { *output = reference; }
    return error;
}
}
