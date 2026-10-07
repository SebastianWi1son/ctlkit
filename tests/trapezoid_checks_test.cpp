#include <planning/trapezoid/solver/check/configuration.hpp>
#include <planning/trapezoid/solver/check/input.hpp>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>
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

std::uint32_t bits(float value) {
    static_assert(sizeof(float) == sizeof(std::uint32_t), "Tests require float32");
    std::uint32_t result;
    std::memcpy(&result, &value, sizeof(result));
    return result;
}

struct ScalarCase {
    float value;
    bool finite;
    bool positive;
};

struct RateCase {
    float value;
    bool accepted;
};

} // namespace

int main() {
    using Error = tp::SolverError;
    using Float = std::numeric_limits<float>;
    const float infinity = Float::infinity();
    const float nan = Float::quiet_NaN();

    // Independently classified IEEE-754 inputs, not DUT-generated values.
    // These are predicate/error-category checks: no approximate numeric oracle
    // or tolerance is used. Finite positive values, including subnormals,
    // satisfy the input contract even if later arithmetic would be unsafe.
    const ScalarCase scalars[] = {
        {-Float::max(), true, false},
        {-1.0f, true, false},
        {-Float::denorm_min(), true, false},
        {-0.0f, true, false},
        {0.0f, true, false},
        {Float::denorm_min(), true, true},
        {Float::min(), true, true},
        {1.0f, true, true},
        {Float::max(), true, true},
        {-infinity, false, false},
        {infinity, false, false},
        {nan, false, false},
    };

    for (const auto &rate : scalars) {
        for (const auto &accel : scalars) {
            const tp::RateTrapezoidConstrains constraints{rate.value, accel.value};
            const auto rate_before = bits(constraints.max_rate_);
            const auto accel_before = bits(constraints.max_accel_);
            const auto expected = rate.positive && accel.positive
                ? Error::none : Error::invalid_constraints;
            check(tp::check::validate_constraints(constraints) == expected,
                  "constraint classification");
            check(bits(constraints.max_rate_) == rate_before
                      && bits(constraints.max_accel_) == accel_before,
                  "constraints are unchanged, including NaN and signed zero");
        }
    }

    const tp::RateTrapezoidConstrains constraints{2.0f, 1.0f};
    // 2 is an exact binary value; nextafter supplies the adjacent floats on
    // each side of the analytically specified inclusive rate limit.
    const RateCase rates[] = {
        {-infinity, false}, {infinity, false}, {nan, false},
        {-Float::max(), false}, {Float::max(), false},
        {-std::nextafter(2.0f, infinity), false},
        {std::nextafter(2.0f, infinity), false},
        {-2.0f, true}, {2.0f, true},
        {-std::nextafter(2.0f, 0.0f), true},
        {std::nextafter(2.0f, 0.0f), true},
        {-1.0f, true}, {1.0f, true}, {-0.0f, true}, {0.0f, true},
        {-Float::denorm_min(), true}, {Float::denorm_min(), true},
    };
    for (const auto &value : scalars) {
        for (const auto &rate : rates) {
            const auto expected = value.finite && rate.accepted
                ? Error::none : Error::invalid_initial_state;
            check(tp::check::validate_initial_state(value.value, rate.value, constraints) == expected,
                  "initial-state classification");
            check(bits(constraints.max_rate_) == bits(2.0f)
                      && bits(constraints.max_accel_) == bits(1.0f),
                  "initial-state check preserves constraints");
        }
        check(tp::check::validate_target(value.value)
                  == (value.finite ? Error::none : Error::invalid_target),
              "target classification");
        check(tp::check::validate_dt(value.value)
                  == (value.positive ? Error::none : Error::invalid_dt),
              "dt classification");
    }

    // The inclusive rate-limit property also holds at float extremes.
    for (float limit : {Float::denorm_min(), Float::min(), Float::max()}) {
        const tp::RateTrapezoidConstrains extreme{limit, 1.0f};
        check(tp::check::validate_initial_state(0.0f, limit, extreme) == Error::none,
              "positive extreme rate endpoint is accepted");
        check(tp::check::validate_initial_state(0.0f, -limit, extreme) == Error::none,
              "negative extreme rate endpoint is accepted");
        const float outside = std::nextafter(limit, infinity);
        check(tp::check::validate_initial_state(0.0f, outside, extreme) == Error::invalid_initial_state,
              "positive adjacent extreme rate is rejected");
        check(tp::check::validate_initial_state(0.0f, -outside, extreme) == Error::invalid_initial_state,
              "negative adjacent extreme rate is rejected");
    }

    return failures == 0 ? 0 : 1;
}
