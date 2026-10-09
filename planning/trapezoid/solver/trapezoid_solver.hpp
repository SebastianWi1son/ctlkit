#pragma once

#include "planning/trapezoid/core/contracts/constraints.hpp"
#include "planning/trapezoid/solver/contracts/policy.hpp"
#include "planning/trapezoid/solver/contracts/result.hpp"

#include <limits>

namespace ctl::planning::trapezoid {

class RateTrapezoidSolver {
public:
    explicit RateTrapezoidSolver(const RateTrapezoidConstrains &constraints,
                                BrakingPolicy policy = BrakingPolicy::cross_and_return);

    [[nodiscard]] SolverError initialize(float value, float rate = 0.0f);
    [[nodiscard]] SolverResult solve(float target, float dt);
    void reset();

    [[nodiscard]] SolverError configuration_error() const;
    const ReferenceState &get_state() const { return runtime_.reference_; }
    bool initialized() const { return runtime_.initialized_; }
    bool finished() const { return runtime_.finished_; }

private:
    struct Runtime {
        RateTrapezoidProfile profile_;
        ReferenceState reference_ = {
            std::numeric_limits<float>::quiet_NaN(),
            std::numeric_limits<float>::quiet_NaN(),
            std::numeric_limits<float>::quiet_NaN()
        };
        float target_ = 0.0f;
        float elapsed_ = 0.0f;
        bool initialized_ = false;
        bool has_target_ = false;
        bool finished_ = false;
        TargetMode mode_ = TargetMode::planned;
        TargetIssue issue_ = TargetIssue::none;
    };

    // Query commits only after all checks pass.
    [[nodiscard]] SolverError advance_runtime(Runtime &candidate, float dt) const;
    SolverResult reject_tick(SolverError error) const;

    RateTrapezoidConstrains constraints_;
    BrakingPolicy policy_;
    Runtime runtime_;
};

}
