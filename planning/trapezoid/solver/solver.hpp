#pragma once

#include "planning/trapezoid/solver/solve/target_decision.hpp"

namespace ctl::planning::trapezoid {

// Reserved upper-layer declarations; implementation is outside this batch.
class RateTrapezoidSolver {
public:
    explicit RateTrapezoidSolver(const RateTrapezoidConstrains &constraints);
    [[nodiscard]] SolverError initialize(float position, float velocity = 0.0f);
    [[nodiscard]] SolverResult clac(float target_position, float dt);

private:

};

} // namespace ctl::planning::trapezoid
