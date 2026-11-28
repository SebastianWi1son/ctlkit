#include "pid/solver/contracts/checkpoint.hpp"
#include "pid/solver/contracts/snapshot.hpp"
#include <planning/trapezoid/core/contracts/constraints.hpp>
#include <planning/trapezoid/core/contracts/profile.hpp>
#include <planning/trapezoid/core/contracts/reference_state.hpp>
#include <planning/trapezoid/core/evaluate/phase_reference.hpp>
#include <planning/trapezoid/core/math/math.hpp>
#include <planning/trapezoid/core/math/numerics.hpp>
#include <planning/trapezoid/core/plan/profile_construction.hpp>
#include <planning/trapezoid/core/trapezoid.hpp>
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
#include <planning/trapezoid/solver/trapezoid_solver.hpp>
#include <planning/smooth_planner/core/smooth_planner.hpp>
#include <planning/smooth_planner/solver/check/checks.hpp>
#include <planning/smooth_planner/solver/contracts/stage_values.hpp>
#include <signal/lpf/core/lpf.hpp>
#include <signal/ramp/core/ramp.hpp>
#include <signal/deadzone/core/deadzone.hpp>
#include <signal/shared/error.hpp>
#include <pid/solver/pid_solver.hpp>
#include <pid/solver/contracts/period.hpp>
#include <pid/solver/check/period.hpp>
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

static_assert(std::is_same_v<decltype(std::isfinite(0.0f)), bool>);
#include <signal/lpf/solver/lpf_solver.hpp>
#include <signal/ramp/solver/ramp_solver.hpp>
static_assert(std::is_same_v<decltype(&ctl::signal::lpf::Solver::solve),
    ctl::signal::lpf::Result (ctl::signal::lpf::Solver::*)(float, float)>);
static_assert(std::is_same_v<decltype(&ctl::signal::ramp::Solver::solve),
    ctl::signal::ramp::Result (ctl::signal::ramp::Solver::*)(float, float)>);

#include <planning/smooth_planner/solver/smooth_planner_solver.hpp>
static_assert(std::is_same_v<decltype(&ctl::planning::smooth_planner::Solver::solve),
    ctl::planning::smooth_planner::Result (ctl::planning::smooth_planner::Solver::*)(float, float)>);

#include <signal/deadzone/solver/deadzone_solver.hpp>
static_assert(std::is_same_v<decltype(&ctl::signal::deadzone::Solver::solve),
    ctl::signal::deadzone::Result (ctl::signal::deadzone::Solver::*)(float) const>);

#include <pid/core/pid.hpp>
#include <pid/solver/pid_solver.hpp>
static_assert(std::is_same_v<decltype(&ctl::pid::PID::solve),
    ctl::pid::Result (ctl::pid::PID::*)(float, float, float, const ctl::pid::Ports *)>);
static_assert(std::is_same_v<decltype(&ctl::pid::PID::solve_with_diagnostics),
    ctl::pid::Result (ctl::pid::PID::*)(float, float, float, ctl::pid::Diagnostics &, const ctl::pid::Ports *)>);
static_assert(std::is_same_v<decltype(&ctl::pid::Core::calc),
    ctl::pid::Candidate (*)(const ctl::pid::Config &, const ctl::pid::History &,
                           const ctl::pid::StepInput &)>);

static_assert(std::is_same_v<decltype(ctl::pid::Candidate{}.error_), ctl::pid::CoreError>);
static_assert(std::is_same_v<decltype(ctl::pid::Result{}.error_), ctl::pid::Error>);

static_assert(std::is_same_v<decltype(ctl::pid::Candidate{}.status_), ctl::pid::StepStatus>);
static_assert(std::is_constructible_v<ctl::pid::PID, const ctl::pid::Config &>);
static_assert(std::is_constructible_v<ctl::pid::PID, const ctl::pid::Config &,
    const ctl::pid::PeriodPolicy &>);
static_assert(std::is_same_v<decltype(std::declval<const ctl::pid::PID &>().status()), ctl::pid::Status>);
