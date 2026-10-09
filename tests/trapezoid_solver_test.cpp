#include "planning/trapezoid/solver/trapezoid_solver.hpp"
#include "planning/trapezoid/solver/solve/time.hpp"
#include "planning/trapezoid/solver/check/evaluate.hpp"

#include <cmath>
#include <cstdio>
#include <limits>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace tp = ctl::planning::trapezoid;

int failures = 0;
#define CHECK(x) do { if (!(x)) { std::printf("FAIL %s\n", #x); ++failures; } } while (0)

bool same(const tp::ReferenceState &a, const tp::ReferenceState &b) {
    return a.value_ == b.value_ && a.rate_ == b.rate_ && a.accel_ == b.accel_;
}

void golden(const char *path) {
    std::ifstream input(path);
    CHECK(input.good());
    std::map<std::string, float> params;
    std::vector<std::string> rows;
    std::string line;
    double tolerance = -1;
    while (std::getline(input, line)) {
        if (line.rfind("# params: ", 0) == 0) {
            std::istringstream fields(line.substr(10));
            std::string field;
            while (fields >> field) {
                const auto separator = field.find('=');
                params[field.substr(0, separator)] = std::stof(field.substr(separator + 1));
            }
        } else if (line.rfind("# tol: ", 0) == 0) {
            tolerance = std::stod(line.substr(7));
        } else if (!line.empty() && line[0] != '#') { rows.push_back(line); }
    }
    CHECK(tolerance >= 0 && !rows.empty());
    if (tolerance < 0 || rows.empty()) { return; }
    const tp::RateTrapezoidConstrains constraints{params.at("max_rate"), params.at("max_accel")};
    tp::RateTrapezoidSolver solver(constraints);
    CHECK(solver.initialize(params.at("start"), params.at("start_rate")) == tp::SolverError::none);
    const float duration = params.at("t_accel") + params.at("t_cruise") + params.at("t_brake");
    float elapsed_previous = 0;
    for (const auto &row : rows) {
        std::istringstream values(row);
        float elapsed;
        double value, rate, accel;
        values >> elapsed >> value >> rate >> accel;
        CHECK(!values.fail());
        // initialize specifies acceleration zero; core's t=0 phase sample is
        // not an online tick, which must advance a strictly positive dt.
        if (elapsed == 0) { continue; }
        const auto result = solver.solve(params.at("target"), elapsed - elapsed_previous);
        CHECK(result.error_ == tp::SolverError::none);
        CHECK(std::fabs(static_cast<double>(result.state_.value_) - value) <= tolerance);
        CHECK(std::fabs(static_cast<double>(result.state_.rate_) - rate) <= tolerance);
        CHECK(std::fabs(static_cast<double>(result.state_.accel_) - accel) <= tolerance);
        CHECK(result.finished_ == (elapsed >= duration));
        CHECK(result.mode_ == tp::TargetMode::planned && result.issue_ == tp::TargetIssue::none);
        CHECK(same(solver.get_state(), result.state_));
        elapsed_previous = elapsed;
    }
    std::printf("online golden: %s, %zu rows\n", path, rows.size());
}

void properties() {
    using Float = std::numeric_limits<float>;
    const tp::RateTrapezoidConstrains constraints{2.0f, 1.0f};
    const float nan = std::numeric_limits<float>::quiet_NaN();
    tp::RateTrapezoidSolver solver(constraints);
    CHECK(solver.solve(4.0f, 1.0f).error_ == tp::SolverError::not_initialized);
    CHECK(std::isnan(solver.get_state().value_));
    CHECK(solver.initialize(0.0f) == tp::SolverError::none);

    // Independent exact trajectory: a=1, vmax=2, span=4 from rest.
    // Accelerate for 2s, brake for 2s. x=t^2/2 for t<=2;
    // x=4-(4-t)^2/2 afterwards. Dyadic operations have zero rounding here.
    const tp::ReferenceState expected[] = {
        {0.5f, 1.0f, 1.0f}, {2.0f, 2.0f, -1.0f},
        {3.5f, 1.0f, -1.0f}, {4.0f, 0.0f, 0.0f}
    };
    for (unsigned int index = 0; index < 4; ++index) {
        const auto result = solver.solve(4.0f, 1.0f);
        CHECK(result.error_ == tp::SolverError::none);
        CHECK(same(result.state_, expected[index]));
        CHECK(result.finished_ == (index == 3));
    }
    CHECK(solver.solve(4.0f, std::numeric_limits<float>::max()).finished_);

    CHECK(solver.initialize(0.0f) == tp::SolverError::none);
    CHECK(solver.solve(4.0f, 1.0f).error_ == tp::SolverError::none);
    auto omitted = solver;
    const auto state = solver.get_state();
    CHECK(solver.solve(nan, 0.5f).error_ == tp::SolverError::invalid_target);
    CHECK(same(solver.get_state(), state));
    CHECK(solver.solve(1.0f, nan).error_ == tp::SolverError::invalid_dt);
    CHECK(same(solver.get_state(), state));
    CHECK(solver.initialize(nan) == tp::SolverError::invalid_initial_state);
    CHECK(same(solver.get_state(), state));
    auto continued = solver;
    auto continued_reference = omitted;
    // Same-goal continuation exposes any hidden clock change on a rejected tick.
    const auto after_reject = continued.solve(4.0f, 0.5f);
    const auto after_omission = continued_reference.solve(4.0f, 0.5f);
    CHECK(after_reject.error_ == tp::SolverError::none);
    CHECK(after_omission.error_ == tp::SolverError::none);
    CHECK(same(after_reject.state_, after_omission.state_));
    const auto replanned = solver.solve(1.0f, 0.5f);
    const auto reference = omitted.solve(1.0f, 0.5f);
    CHECK(replanned.error_ == tp::SolverError::none && reference.error_ == tp::SolverError::none);
    CHECK(same(replanned.state_, reference.state_));
    // Restart at x=1/2,v=1. Brake with a=-1 for 1/2s:
    // x=1/2+1/2-(1/2)*(1/2)^2=7/8, v=1/2.
    CHECK(replanned.state_.value_ == 0.875f && replanned.state_.rate_ == 0.5f);
    CHECK(solver.solve(1.0f, 0.5f).finished_);

    tp::RateTrapezoidSolver bypass(constraints, tp::BrakingPolicy::bypass);
    CHECK(bypass.initialize(0.0f, 1.0f) == tp::SolverError::none);
    // v^2/(2a)=1/2 > the prescribed 1/4 target span.
    const auto result = bypass.solve(0.25f, 0.125f);
    CHECK(result.error_ == tp::SolverError::none && result.finished_);
    CHECK(result.mode_ == tp::TargetMode::bypassed);
    CHECK(result.issue_ == tp::TargetIssue::insufficient_braking_span);
    CHECK(result.state_.value_ == 0.25f && result.state_.rate_ == 0.0f && result.state_.accel_ == 0.0f);
    CHECK(bypass.solve(0.25f, nan).error_ == tp::SolverError::invalid_dt);
    CHECK(same(bypass.get_state(), result.state_));
    CHECK(bypass.solve(0.25f, 0.125f).mode_ == tp::TargetMode::bypassed);
    const auto restarted = bypass.solve(1.0f, 0.125f);
    CHECK(restarted.error_ == tp::SolverError::none && restarted.mode_ == tp::TargetMode::planned);
    CHECK(!restarted.finished_ && restarted.issue_ == tp::TargetIssue::none);
    // From x=1/4, v=0: x=1/4+(1/2)*(1/8)^2=33/128, v=1/8.
    CHECK(restarted.state_.value_ == 0.2578125f && restarted.state_.rate_ == 0.125f);

    tp::RateTrapezoidSolver invalid(constraints, static_cast<tp::BrakingPolicy>(9));
    CHECK(invalid.configuration_error() == tp::SolverError::invalid_policy);
    CHECK(invalid.initialize(0.0f) == tp::SolverError::invalid_policy);
    CHECK(solver.initialize(-std::numeric_limits<float>::max()) == tp::SolverError::none);
    const auto held = solver.get_state();
    CHECK(solver.solve(std::numeric_limits<float>::max(), 1.0f).error_ == tp::SolverError::numerical_failure);
    CHECK(same(solver.get_state(), held));

    float elapsed = 0.0f;
    // Binary32 ulp(1)=2^-23; adding 2^-149 cannot advance it.
    CHECK(tp::detail::advance_elapsed(1.0f, 2.0f,
        std::numeric_limits<float>::denorm_min(), elapsed) == tp::SolverError::numerical_failure);
    CHECK(tp::detail::advance_elapsed(1.0f, 2.0f,
        std::numeric_limits<float>::max(), elapsed) == tp::SolverError::none && elapsed == 2.0f);
    CHECK(tp::detail::advance_elapsed(std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), elapsed)
        == tp::SolverError::none && elapsed == std::numeric_limits<float>::max());
    solver.reset();
    CHECK(!solver.initialized() && !solver.finished());
    CHECK(std::isnan(solver.get_state().value_));
    CHECK(solver.solve(0.0f, 1.0f).error_ == tp::SolverError::not_initialized);
    CHECK(std::isnan(solver.get_state().rate_) && std::isnan(solver.get_state().accel_));
    tp::SolverResult empty;
    CHECK(empty.error_ == tp::SolverError::not_initialized && !empty.finished_);
    CHECK(std::isnan(empty.state_.value_) && std::isnan(empty.state_.rate_) && std::isnan(empty.state_.accel_));

    // Invalid constraints have priority over policy, initialization and inputs.
    for (float bad : {0.0f, -0.0f, -1.0f, nan, Float::infinity(), -Float::infinity()}) {
        for (bool rate_invalid : {false, true}) {
            tp::RateTrapezoidSolver bad_solver(rate_invalid ? tp::RateTrapezoidConstrains{bad, 1}
                                                          : tp::RateTrapezoidConstrains{2, bad},
                                              static_cast<tp::BrakingPolicy>(9));
            CHECK(bad_solver.configuration_error() == tp::SolverError::invalid_constraints);
            CHECK(bad_solver.initialize(nan) == tp::SolverError::invalid_constraints);
            CHECK(bad_solver.solve(nan, nan).error_ == tp::SolverError::invalid_constraints);
            bad_solver.reset();
            CHECK(bad_solver.configuration_error() == tp::SolverError::invalid_constraints);
        }
    }
    CHECK(invalid.solve(nan, nan).error_ == tp::SolverError::invalid_policy);
    for (float sign : {-1.0f, 1.0f}) {
        CHECK(solver.initialize(4, sign * constraints.max_rate_) == tp::SolverError::none);
        CHECK(solver.get_state().value_ == 4 && solver.get_state().rate_ == sign * constraints.max_rate_);
        CHECK(solver.initialize(4, sign * std::nextafter(constraints.max_rate_, Float::infinity()))
              == tp::SolverError::invalid_initial_state);
    }

    CHECK(solver.initialize(0) == tp::SolverError::none);
    CHECK(solver.solve(4, 1).error_ == tp::SolverError::none);
    auto uninterrupted = solver;
    const auto accepted = solver.get_state();
    auto reject = [&](float target, float dt, tp::SolverError error) {
        const auto result = solver.solve(target, dt);
        CHECK(result.error_ == error);
        CHECK(same(result.state_, accepted) && same(solver.get_state(), accepted));
        CHECK(!result.finished_ && result.mode_ == tp::TargetMode::planned && result.issue_ == tp::TargetIssue::none);
    };
    for (float bad_dt : {0.0f, -0.0f, -1.0f, nan, Float::infinity(), -Float::infinity()}) {
        reject(1, bad_dt, tp::SolverError::invalid_dt);
    }
    for (float bad_target : {nan, Float::infinity(), -Float::infinity()}) {
        reject(bad_target, 1, tp::SolverError::invalid_target);
    }
    // At elapsed=1, dt=2^-149 is below half ulp(1)=2^-24.
    reject(4, Float::denorm_min(), tp::SolverError::numerical_failure);
    CHECK(solver.initialize(nan) == tp::SolverError::invalid_initial_state);
    CHECK(solver.initialize(0, Float::infinity()) == tp::SolverError::invalid_initial_state);
    CHECK(solver.initialize(0, 3) == tp::SolverError::invalid_initial_state);
    CHECK(same(solver.get_state(), accepted));
    for (unsigned int tick = 0; tick < 6; ++tick) {
        const auto recovery = solver.solve(4, 0.5f);
        const auto control = uninterrupted.solve(4, 0.5f);
        CHECK(recovery.error_ == tp::SolverError::none && control.error_ == tp::SolverError::none);
        CHECK(same(recovery.state_, control.state_) && recovery.finished_ == control.finished_);
    }
    const auto finished = solver.solve(4, 1);
    CHECK(finished.finished_);
    CHECK(solver.solve(nan, 1).finished_ && solver.finished());
    CHECK(solver.initialize(4, 0) == tp::SolverError::none);
    CHECK(!solver.finished());
    const auto stationary = solver.solve(4, 1);
    CHECK(stationary.error_ == tp::SolverError::none && stationary.finished_);
    CHECK(stationary.state_.value_ == 4 && stationary.state_.rate_ == 0 && stationary.state_.accel_ == 0);

    for (float sign : {-1.0f, 1.0f}) {
        tp::RateTrapezoidSolver moving(constraints);
        CHECK(moving.initialize(0, sign) == tp::SolverError::none);
        const auto first = moving.solve(0, 0.25f);
        CHECK(first.error_ == tp::SolverError::none && !first.finished_);
        auto positive_zero = moving;
        const auto signed_zero = moving.solve(-0.0f, 0.25f);
        const auto zero = positive_zero.solve(0.0f, 0.25f);
        CHECK(signed_zero.error_ == tp::SolverError::none && same(signed_zero.state_, zero.state_));
        CHECK(moving.solve(0, Float::max()).finished_);
        tp::RateTrapezoidSolver mirror(constraints, tp::BrakingPolicy::bypass);
        CHECK(mirror.initialize(0, sign) == tp::SolverError::none);
        const auto bypassed = mirror.solve(sign * 0.25f, 0.25f);
        CHECK(bypassed.error_ == tp::SolverError::none && bypassed.finished_);
        CHECK(bypassed.mode_ == tp::TargetMode::bypassed && bypassed.issue_ == tp::TargetIssue::insufficient_braking_span);
        CHECK(bypassed.state_.value_ == sign * 0.25f && bypassed.state_.rate_ == 0 && bypassed.state_.accel_ == 0);
        const auto bypass_fault = mirror.solve(1, 0);
        CHECK(bypass_fault.error_ == tp::SolverError::invalid_dt && bypass_fault.finished_);
        CHECK(bypass_fault.mode_ == bypassed.mode_ && bypass_fault.issue_ == bypassed.issue_);
        CHECK(mirror.solve(sign * 0.25f, 1).issue_ == tp::TargetIssue::insufficient_braking_span);
        CHECK(mirror.initialize(0, sign) == tp::SolverError::none);
        // Exact braking span is 1/2: equality remains planned.
        CHECK(mirror.solve(sign * 0.5f, 0.25f).mode_ == tp::TargetMode::planned);
        CHECK(mirror.initialize(0, sign) == tp::SolverError::none);
        // Target behind current motion requires an ordinary reversal plan.
        CHECK(mirror.solve(-sign, 0.25f).mode_ == tp::TargetMode::planned);
    }
    tp::RateTrapezoidSolver overflow({2, 4});
    CHECK(overflow.initialize(0) == tp::SolverError::none);
    CHECK(overflow.solve(4, 0.5f).error_ == tp::SolverError::none);
    auto before_overflow = overflow;
    const auto held_overflow = overflow.get_state();
    // The residual's 4*(FLT_MAX-1/2) exceeds binary32's finite range.
    const auto failure = overflow.solve(Float::max(), 0.25f);
    CHECK(failure.error_ == tp::SolverError::numerical_failure);
    CHECK(same(failure.state_, held_overflow) && same(overflow.get_state(), held_overflow));
    const auto resumed = overflow.solve(4, 0.5f);
    const auto skipped = before_overflow.solve(4, 0.5f);
    CHECK(resumed.error_ == tp::SolverError::none && skipped.error_ == tp::SolverError::none);
    CHECK(same(resumed.state_, skipped.state_) && resumed.finished_ == skipped.finished_);

    tp::RateTrapezoidSolver bypass_overflow(constraints, tp::BrakingPolicy::bypass);
    CHECK(bypass_overflow.initialize(-Float::max(), 1) == tp::SolverError::none);
    const auto bypass_seed = bypass_overflow.get_state();
    // Target-start exceeds binary32 range. The checked bypass path must return
    // an error rather than call the unchecked bool predicate's abort path.
    const auto bypass_numeric = bypass_overflow.solve(Float::max(), 0.25f);
    CHECK(bypass_numeric.error_ == tp::SolverError::numerical_failure);
    CHECK(same(bypass_numeric.state_, bypass_seed) && same(bypass_overflow.get_state(), bypass_seed));
    CHECK(bypass.initialize(0, 1) == tp::SolverError::none);
    const auto initialized_fault = bypass.solve(1, 0);
    CHECK(initialized_fault.error_ == tp::SolverError::invalid_dt && !initialized_fault.finished_);
    CHECK(initialized_fault.mode_ == tp::TargetMode::planned && initialized_fault.issue_ == tp::TargetIssue::none);
    solver.reset();
    CHECK(!solver.initialized() && !solver.finished());
    CHECK(std::isnan(solver.get_state().value_) && std::isnan(solver.get_state().rate_) && std::isnan(solver.get_state().accel_));

    // Limits are closed: adjacent floats outside each bound are invalid.
    CHECK(tp::check::validate_reference_limits({0, 2, 1}, constraints) == tp::SolverError::none);
    for (float sign : {-1.0f, 1.0f}) {
        CHECK(tp::check::validate_reference_limits({0, sign * std::nextafter(2.0f, Float::infinity()), 0}, constraints)
              == tp::SolverError::numerical_failure);
        CHECK(tp::check::validate_reference_limits({0, 0, sign * std::nextafter(1.0f, Float::infinity())}, constraints)
              == tp::SolverError::numerical_failure);
    }
    for (const tp::ReferenceState &state_bad : {tp::ReferenceState{nan, 0, 0}, {0, nan, 0}, {0, 0, nan},
                                               {Float::infinity(), 0, 0}, {0, Float::infinity(), 0}, {0, 0, Float::infinity()}}) {
        CHECK(tp::check::validate_reference_limits(state_bad, constraints) == tp::SolverError::numerical_failure);
    }
    CHECK(tp::detail::advance_elapsed(1, 2, 0, elapsed) == tp::SolverError::invalid_dt);
    CHECK(tp::detail::advance_elapsed(1, 2, nan, elapsed) == tp::SolverError::invalid_dt);
    for (float bad_time : {-1.0f, nan, Float::infinity()}) {
        CHECK(tp::detail::advance_elapsed(bad_time, 2, 1, elapsed) == tp::SolverError::numerical_failure);
        CHECK(tp::detail::advance_elapsed(0, bad_time, 1, elapsed) == tp::SolverError::numerical_failure);
    }
    CHECK(tp::detail::advance_elapsed(3, 2, 1, elapsed) == tp::SolverError::numerical_failure);
}

int main(int argc, char **argv) {
    if (argc < 2) { return 2; }
    for (int index = 1; index < argc; ++index) { golden(argv[index]); }
    properties();
    std::printf("Trapezoid online solver: %d failures\n", failures);
    return failures ? 1 : 0;
}
