#include <planning/trapezoid/planner/contracts/constraints.hpp>
#include <planning/models/trapezoid/planner/contracts/constraints.hpp>
#include <planning/trapezoid/planner/contracts/profile.hpp>
#include <planning/models/trapezoid/planner/contracts/profile.hpp>
#include <planning/trapezoid/planner/contracts/reference_state.hpp>
#include <planning/models/trapezoid/planner/contracts/reference_state.hpp>
#include <planning/trapezoid/planner/evaluate/phase_reference.hpp>
#include <planning/models/trapezoid/planner/evaluate/phase_reference.hpp>
#include <planning/trapezoid/planner/math/math.hpp>
#include <planning/models/trapezoid/planner/math/math.hpp>
#include <planning/trapezoid/planner/plan/profile_construction.hpp>
#include <planning/models/trapezoid/planner/plan/profile_construction.hpp>
#include <planning/trapezoid/planner/planner.hpp>
#include <planning/models/trapezoid/planner/planner.hpp>
#include <planning/trapezoid/solver/check/braking_span.hpp>
#include <planning/models/trapezoid/solver/check/braking_span.hpp>
#include <planning/trapezoid/solver/check/configuration.hpp>
#include <planning/models/trapezoid/solver/check/configuration.hpp>
#include <planning/trapezoid/solver/check/evaluate.hpp>
#include <planning/models/trapezoid/solver/check/evaluate.hpp>
#include <planning/trapezoid/solver/check/evaluate_numerics.hpp>
#include <planning/models/trapezoid/solver/check/evaluate_numerics.hpp>
#include <planning/trapezoid/solver/check/input.hpp>
#include <planning/models/trapezoid/solver/check/input.hpp>
#include <planning/trapezoid/solver/check/plan_numerics.hpp>
#include <planning/models/trapezoid/solver/check/plan_numerics.hpp>
#include <planning/trapezoid/solver/check/profile.hpp>
#include <planning/models/trapezoid/solver/check/profile.hpp>
#include <planning/trapezoid/solver/contracts/error.hpp>
#include <planning/models/trapezoid/solver/contracts/error.hpp>
#include <planning/trapezoid/solver/contracts/policy.hpp>
#include <planning/models/trapezoid/solver/contracts/policy.hpp>
#include <planning/trapezoid/solver/contracts/result.hpp>
#include <planning/models/trapezoid/solver/contracts/result.hpp>
#include <planning/trapezoid/solver/solve/target_decision.hpp>
#include <planning/models/trapezoid/solver/solve/target_decision.hpp>
#include <planning/trapezoid/solver/solver.hpp>
#include <planning/models/trapezoid/solver/solver.hpp>
#include <planning/smooth_planner/smooth_planner.hpp>
#include <planning/models/smooth_planner/core/smooth_planner.hpp>
#include <planning/smooth_planner/solver/check/checks.hpp>
#include <planning/models/smooth_planner/solver/check/checks.hpp>
#include <planning/smooth_planner/solver/contracts/stage_values.hpp>
#include <planning/models/smooth_planner/solver/contracts/stage_values.hpp>
#include <signal/lpf.hpp>
#include <signal/models/lpf/core/lpf.hpp>
#include <signal/ramp.hpp>
#include <signal/models/ramp/core/ramp.hpp>
#include <signal/deadzone.hpp>
#include <signal/models/deadzone/core/deadzone.hpp>
#include <signal/solver/contracts/error.hpp>
#include <signal/shared/error.hpp>
#include <pid/pid.hpp>
#include <type_traits>

static_assert(std::is_same_v<decltype(&ctl::signal::LPF::calc),
    float (ctl::signal::LPF::*)(float, float)>);
static_assert(std::is_same_v<decltype(&ctl::signal::Ramp::calc),
    float (ctl::signal::Ramp::*)(float, float)>);
static_assert(std::is_same_v<decltype(&ctl::signal::Deadzone::calc),
    float (ctl::signal::Deadzone::*)(float) const>);
static_assert(std::is_same_v<decltype(&ctl::planning::SmoothPlanner::calc),
    float (ctl::planning::SmoothPlanner::*)(float, float)>);

#include <shared/numeric_predicates.hpp>
#include <signal/shared/numeric_predicates.hpp>
#include <planning/shared/numeric_predicates.hpp>

constexpr auto predicate_library = &ctl::shared::is_finite;
constexpr auto predicate_signal = &ctl::signal::predicates::is_finite;
constexpr auto predicate_planning = &ctl::planning::predicates::is_finite;
static_assert(predicate_library == predicate_signal);
static_assert(predicate_library == predicate_planning);
