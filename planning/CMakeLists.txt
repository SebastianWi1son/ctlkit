add_library(ctl_planning STATIC
    models/smooth_planner/core/smooth_planner.cpp
    models/smooth_planner/solver/check/checks.cpp
    models/smooth_planner/solver/check/checks.hpp
    models/smooth_planner/solver/contracts/stage_values.hpp
    models/trapezoid/planner/planner.cpp
    models/trapezoid/planner/plan/profile_construction.cpp
    models/trapezoid/planner/evaluate/phase_reference.cpp
    models/trapezoid/solver/check/braking_span.cpp
    models/trapezoid/solver/check/configuration.cpp
    models/trapezoid/solver/check/input.cpp
    models/trapezoid/solver/check/profile.cpp
    models/trapezoid/solver/check/evaluate_numerics.cpp
    models/trapezoid/solver/check/evaluate.cpp
    models/trapezoid/solver/check/plan_timing.cpp
    models/trapezoid/solver/check/plan_numerics.cpp
    models/trapezoid/solver/solve/target_decision.cpp
    smooth_planner.hpp
    models/smooth_planner/core/smooth_planner.hpp
    models/trapezoid/planner/contracts/reference_state.hpp
    models/trapezoid/planner/contracts/constraints.hpp
    models/trapezoid/planner/contracts/profile.hpp
    models/trapezoid/planner/math/math.hpp
    models/trapezoid/planner/planner.hpp
    models/trapezoid/planner/plan/profile_construction.hpp
    models/trapezoid/planner/evaluate/phase_reference.hpp
    models/trapezoid/solver/contracts/policy.hpp
    models/trapezoid/solver/contracts/error.hpp
    models/trapezoid/solver/contracts/result.hpp
    models/trapezoid/solver/check/braking_span.hpp
    models/trapezoid/solver/check/configuration.hpp
    models/trapezoid/solver/check/input.hpp
    models/trapezoid/solver/check/profile.hpp
    models/trapezoid/solver/check/evaluate_numerics.hpp
    models/trapezoid/solver/check/evaluate.hpp
    models/trapezoid/solver/check/plan_numerics.hpp
    models/trapezoid/solver/solve/target_decision.hpp
    models/trapezoid/solver/solver.hpp
)
add_library(ctlkit::planning ALIAS ctl_planning)
target_include_directories(ctl_planning PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
target_compile_features(ctl_planning PUBLIC cxx_std_17)
target_link_libraries(ctl_planning PUBLIC ctlkit::signal ctlkit::shared)
