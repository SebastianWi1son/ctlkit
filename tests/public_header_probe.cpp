#include <planning/trapezoid/core/contracts/constraints.hpp>
#include <planning/trapezoid/core/contracts/profile.hpp>
#include <planning/trapezoid/core/contracts/reference_state.hpp>
#include <planning/trapezoid/core/evaluate/phase_reference.hpp>
#include <planning/trapezoid/core/math/math.hpp>
#include <planning/trapezoid/core/plan/profile_construction.hpp>
#include <planning/trapezoid/core/planner.hpp>
#include <planning/trapezoid/solver/check/braking_span.hpp>
#include <planning/trapezoid/solver/check/configuration.hpp>
#include <planning/trapezoid/solver/check/evaluate.hpp>
#include <planning/trapezoid/solver/check/evaluate_numerics.hpp>
#include <planning/trapezoid/solver/check/input.hpp>
#include <planning/trapezoid/solver/check/plan_numerics.hpp>
#include <planning/trapezoid/solver/check/profile.hpp>
#include <planning/trapezoid/solver/contracts/error.hpp>
#include <planning/trapezoid/solver/contracts/policy.hpp>
#include <planning/trapezoid/solver/contracts/result.hpp>
#include <planning/trapezoid/solver/solve/target_decision.hpp>
#include <planning/trapezoid/solver/solver.hpp>
#include <planning/smooth_planner/core/smooth_planner.hpp>
#include <planning/smooth_planner/solver/check/checks.hpp>
#include <planning/smooth_planner/solver/contracts/stage_values.hpp>
#include <signal/lpf/core/lpf.hpp>
#include <signal/ramp/core/ramp.hpp>
#include <signal/deadzone/core/deadzone.hpp>
#include <signal/shared/error.hpp>
#include <pid/pid.hpp>
#include <type_traits>

static_assert(std::is_same_v<decltype(&ctl::signal::lpf::LPF::calc),
    float (ctl::signal::lpf::LPF::*)(float, float)>);
static_assert(std::is_same_v<decltype(&ctl::signal::ramp::Ramp::calc),
    float (ctl::signal::ramp::Ramp::*)(float, float)>);
static_assert(std::is_same_v<decltype(&ctl::signal::deadzone::Deadzone::calc),
    float (ctl::signal::deadzone::Deadzone::*)(float) const>);
static_assert(std::is_same_v<decltype(&ctl::planning::smooth_planner::SmoothPlanner::calc),
    float (ctl::planning::smooth_planner::SmoothPlanner::*)(float, float)>);

#include <common/numeric_predicates.hpp>
#include <signal/shared/numeric_predicates.hpp>
#include <planning/shared/numeric_predicates.hpp>

constexpr auto predicate_library = &ctl::shared::is_finite;
constexpr auto predicate_signal = &ctl::signal::predicates::is_finite;
constexpr auto predicate_planning = &ctl::planning::predicates::is_finite;
static_assert(predicate_library == predicate_signal);
static_assert(predicate_library == predicate_planning);
