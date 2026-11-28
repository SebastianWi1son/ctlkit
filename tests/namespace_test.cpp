#include <pid/solver/pid_solver.hpp>
#include <signal/lpf/core/lpf.hpp>
#include <signal/ramp/core/ramp.hpp>
#include <signal/deadzone/core/deadzone.hpp>
#include <planning/smooth_planner/core/smooth_planner.hpp>

#include <type_traits>
#include <utility>

// Check the public contracts in their actual owning namespaces.
using PID = ctl::pid::PID;
using Config = ctl::pid::Config;
using Ports = ctl::pid::Ports;
using InitialState = ctl::pid::InitialState;
using Calc = float (PID::*)(float, float, float, const Ports *);
using Initialize = bool (PID::*)(const InitialState &);
static_assert(std::is_same<decltype(std::declval<Config &>().kp(0.0f)),
                           Config &>::value, "configuration chaining");
static_assert(std::is_same<decltype(Config().gains_), ctl::pid::Gains>::value,
              "gains ownership");
static_assert(std::is_same<decltype(Config().limits_), ctl::pid::Limits>::value,
              "limits ownership");
static_assert(std::is_same<decltype(Config().tunings_), ctl::pid::Tunings>::value,
              "tunings ownership");
static_assert(std::is_same<decltype(std::declval<const PID &>().get_state()),
                           const ctl::pid::State &>::value, "state contract");
static_assert(std::is_same<decltype(std::declval<const PID &>().status()),
                           ctl::pid::Status>::value, "status contract");
static_assert(std::is_same<decltype(std::declval<const PID &>().checkpoint()),
                           ctl::pid::Checkpoint>::value, "checkpoint contract");
static_assert(noexcept(std::declval<PID &>().rollback(std::declval<const ctl::pid::Checkpoint &>())),
              "rollback contract");
static_assert(std::is_constructible<ctl::signal::lpf::LPF, float>::value, "LPF contract");
static_assert(std::is_constructible<ctl::signal::ramp::Ramp, float>::value, "Ramp contract");
static_assert(std::is_constructible<ctl::signal::deadzone::Deadzone, float, bool>::value,
              "Deadzone contract");
static_assert(std::is_constructible<ctl::planning::smooth_planner::SmoothPlanner, float, float>::value,
              "planner contract");

int main() {
    // Assignment checks both public member signatures.
    Calc calc = &PID::calc;
    Initialize initialize = &PID::initialize;
    (void)calc;
    (void)initialize;
    return 0;
}

static_assert(std::is_aggregate<Config>::value, "configuration remains an aggregate");
static_assert(std::is_same<decltype(Config().limits_.out_range_), ctl::pid::LimitRange>::value,
              "range ownership");
static_assert(!std::is_convertible<ctl::pid::LimitMode, float>::value, "strong enum");
static_assert(std::is_same<decltype(std::declval<Config &>().out_range(1.0f)), Config &>::value, "range chaining");
static_assert(std::is_same<decltype(std::declval<Config &>().out_range(-1.0f, 2.0f)), Config &>::value, "range chaining");
static_assert(std::is_same<decltype(std::declval<Config &>().out_range(ctl::pid::LimitMode::unlimited)), Config &>::value, "range chaining");
static_assert(std::is_same<decltype(std::declval<Config &>().i_range(1.0f)), Config &>::value, "range chaining");
static_assert(std::is_same<decltype(std::declval<Config &>().i_range(-1.0f, 2.0f)), Config &>::value, "range chaining");
static_assert(std::is_same<decltype(std::declval<Config &>().i_range(ctl::pid::LimitMode::unlimited)), Config &>::value, "range chaining");
