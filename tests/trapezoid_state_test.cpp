#include <planning/trapezoid/solver/trapezoid_solver.hpp>
#include <planning/trapezoid/solver/solve/target_decision.hpp>
#include <planning/trapezoid/core/trapezoid.hpp>

#include <cstdio>
#include <initializer_list>

namespace tp = ctl::planning::trapezoid;

tp::TargetDecision decide_from_other_translation_unit(float request, float rate, tp::BrakingPolicy policy);

namespace {

int failures = 0;

void check(bool condition, const char *name) {
    if (!condition) {
        std::printf("FAIL %s\n", name);
        ++failures;
    }
}

} // namespace

int main() {
    const tp::RateTrapezoidConstrains limits{2.0f, 1.0f};

    // Initial conditions and translation invariance; no numeric oracle is
    // inferred from the implementation. Inputs are independently fixed.
    for (float rate : {-1.0f, 1.0f}) {
        const auto origin = tp::RateTrapezoidPlanner::plan_trajectory(0.0f, 0.0f, limits, rate);
        const auto shifted = tp::RateTrapezoidPlanner::plan_trajectory(4.0f, 4.0f, limits, rate);
        check(origin.duration_ > 0.0f, "same target with nonzero rate needs a trajectory");
        check(origin.duration_ == shifted.duration_, "duration is translation invariant");
        check(tp::RateTrapezoidPlanner::reference_at(origin, 0.0f).rate_ == rate, "preserve initial rate at the origin");
        check(tp::RateTrapezoidPlanner::reference_at(shifted, 0.0f).rate_ == rate, "preserve initial rate after translation");
    }

    // Policy predicates use fixed dyadic inputs. With |rate|=1 and accel=1,
    // the exact braking span is 1/2; equality is feasible, 1/4 is not.
    for (float direction : {-1.0f, 1.0f}) {
        const float request = direction * 0.25f;
        const auto bypassed = decide_from_other_translation_unit(request, direction, tp::BrakingPolicy::bypass);
        check(bypassed.mode_ == tp::TargetMode::bypassed, "insufficient span bypasses");
        check(bypassed.issue_ == tp::TargetIssue::insufficient_braking_span, "bypass reports its cause");
        check(bypassed.request_ == request, "bypass preserves raw request");
        const auto crossing = tp::decide_target(0.0f, request, limits, direction, tp::BrakingPolicy::cross_and_return);
        check(crossing.mode_ == tp::TargetMode::planned && crossing.issue_ == tp::TargetIssue::none,
              "cross-and-return accepts the same request");
        check(crossing.request_ == request, "planned decision preserves raw request");
        check(crossing.profile_.target_ == request, "planned target preserves request");
        check(tp::decide_target(0.0f, direction * 0.5f, limits, direction, tp::BrakingPolicy::bypass).mode_ == tp::TargetMode::planned,
              "exact braking boundary stays planned");
        check(tp::decide_target(0.0f, request, limits, 0.0f, tp::BrakingPolicy::bypass).mode_ == tp::TargetMode::planned,
              "near target at rest stays planned");
        check(tp::decide_target(0.0f, -request, limits, direction, tp::BrakingPolicy::bypass).mode_ == tp::TargetMode::planned,
              "target behind current direction stays planned");
        check(tp::decide_target(0.0f, 0.0f, limits, direction, tp::BrakingPolicy::bypass).mode_ == tp::TargetMode::bypassed,
              "same target with nonzero rate bypasses");
    }
    // Fraction: 41*0x1.8f9c18p-7 - 1/2 = -5*2^-28;
    // the next target has residual +21*2^-30. Compare both sides of the
    // exact stopping boundary, independently of rounded braking distance.
    for (float direction : {-1.0f, 1.0f}) {
        const tp::RateTrapezoidConstrains boundary_limits{2, 41};
        const float target = direction * 0x1.8f9c18p-7f;
        check(tp::decide_target(0, target, boundary_limits, direction,
              tp::BrakingPolicy::bypass).mode_ == tp::TargetMode::bypassed,
              "rounded stopping boundary still bypasses insufficient span");
        check(tp::decide_target(0, direction * 0x1.8f9c1ap-7f,
              boundary_limits, direction, tp::BrakingPolicy::bypass).mode_ == tp::TargetMode::planned,
              "next target beyond exact stopping boundary stays planned");
        const auto crossing = tp::decide_target(0, target, boundary_limits,
              direction, tp::BrakingPolicy::cross_and_return);
        check(crossing.mode_ == tp::TargetMode::planned,
              "rounded stopping boundary supports cross-and-return");
        check(tp::RateTrapezoidPlanner::reference_at(crossing.profile_, 0).rate_ == direction,
              "boundary policy preserves initial rate");
    }
    return failures == 0 ? 0 : 1;
}
