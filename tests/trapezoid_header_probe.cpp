#include <planning/trapezoid/planner/trapezoid_planner.hpp>

namespace tp = ctl::planning::trapezoid;

// A second translation unit catches header definitions that violate the ODR.
tp::TargetDecision decide_from_other_translation_unit(float request, float rate, tp::BrakingPolicy policy) {
    return tp::decide_target(0.0f, request, {2.0f, 1.0f}, rate, policy);
}
