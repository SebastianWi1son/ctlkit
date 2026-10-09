#include "planning/trapezoid/solver/trapezoid_solver.hpp"
#include <cmath>
#include <cstdio>
#include <initializer_list>

namespace tp = ctl::planning::trapezoid;

int main() {
    unsigned scenarios = 0, failures = 0, ticks = 0;
    for (float vmax : {.03f, .1f, .3f, 1.0f, 30.0f})
    for (float accel : {.01f, .1f, .3f, 1.0f, 10.0f})
    for (float start : {0.0f, -100.0f, 100.0f, 1000000.0f}) {
        ++scenarios;
        tp::RateTrapezoidSolver solver({vmax, accel});
        if (solver.initialize(start) != tp::SolverError::none) { return 2; }
        bool bad = false;
        const float goals[] = {1, -.1f, -10, .3f, 10, 0};
        for (unsigned goal = 0; goal < 24 && !bad; ++goal) {
            for (unsigned tick = 0; tick < 80; ++tick) {
                ++ticks;
                const float steps[] = {.01f, .005f, .02f, .01f};
                const auto result = solver.solve(start+goals[goal%6], steps[tick%4]);
                if (result.error_ != tp::SolverError::none || !std::isfinite(result.state_.value_)
                    || !std::isfinite(result.state_.rate_) || !std::isfinite(result.state_.accel_)
                    || std::fabs(result.state_.rate_) > vmax || std::fabs(result.state_.accel_) > accel) {
                    std::printf("FAIL replan vmax=%g a=%g start=%g goal_index=%u tick=%u error=%d\n",
                        vmax,accel,start,goal,tick,static_cast<int>(result.error_));
                    bad = true; break;
                }
            }
        }
        bool finished = false;
        if (!bad) {
            for (unsigned tick = 0; tick < 200000; ++tick) {
                ++ticks;
                const auto result = solver.solve(start, .01f);
                if (result.error_ != tp::SolverError::none || !std::isfinite(result.state_.value_)
                    || !std::isfinite(result.state_.rate_) || !std::isfinite(result.state_.accel_)
                    || std::fabs(result.state_.rate_) > vmax || std::fabs(result.state_.accel_) > accel) {
                    std::printf("FAIL final_hold vmax=%g a=%g start=%g tick=%u error=%d\n",
                        vmax,accel,start,tick,static_cast<int>(result.error_));
                    bad = true; break;
                }
                if (result.finished_) {
                    if (result.state_.value_ != start || result.state_.rate_ != 0.0f
                        || result.state_.accel_ != 0.0f) { bad = true; }
                    finished = true;
                    break;
                }
            }
            if (!finished) { bad = true; }
        }
        if (bad) { ++failures; }
    }
    std::printf("replanning scenarios=%u failures=%u accepted_or_attempted_ticks=%u\n",scenarios,failures,ticks);
    return failures ? 1 : 0;
}
