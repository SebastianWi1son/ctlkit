add_library(ctl_planning STATIC
    smooth_planner/core/smooth_planner.cpp
    smooth_planner/solver/check/checks.cpp
    smooth_planner/solver/check/checks.hpp
    smooth_planner/solver/contracts/stage_values.hpp
    trapezoid/core/planner.cpp
    trapezoid/core/plan/profile_construction.cpp
    trapezoid/core/evaluate/phase_reference.cpp
    trapezoid/solver/check/braking_span.cpp
    trapezoid/solver/check/configuration.cpp
    trapezoid/solver/check/input.cpp
    trapezoid/solver/check/profile.cpp
    trapezoid/solver/check/evaluate_numerics.cpp
    trapezoid/solver/check/evaluate.cpp
    trapezoid/solver/check/plan_timing.cpp
    trapezoid/solver/check/plan_numerics.cpp
    trapezoid/solver/solve/target_decision.cpp
    smooth_planner/core/smooth_planner.hpp
    trapezoid/core/contracts/reference_state.hpp
    trapezoid/core/contracts/constraints.hpp
    trapezoid/core/contracts/profile.hpp
    trapezoid/core/math/math.hpp
    trapezoid/core/planner.hpp
    trapezoid/core/plan/profile_construction.hpp
    trapezoid/core/evaluate/phase_reference.hpp
    trapezoid/solver/contracts/policy.hpp
    trapezoid/solver/contracts/error.hpp
    trapezoid/solver/contracts/result.hpp
    trapezoid/solver/check/braking_span.hpp
    trapezoid/solver/check/configuration.hpp
    trapezoid/solver/check/input.hpp
    trapezoid/solver/check/profile.hpp
    trapezoid/solver/check/evaluate_numerics.hpp
    trapezoid/solver/check/evaluate.hpp
    trapezoid/solver/check/plan_numerics.hpp
    trapezoid/solver/solve/target_decision.hpp
    trapezoid/solver/solver.hpp
)
add_library(ctlkit::planning ALIAS ctl_planning)
target_include_directories(ctl_planning PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
target_compile_features(ctl_planning PUBLIC cxx_std_17)
target_link_libraries(ctl_planning PUBLIC ctlkit::signal ctlkit::shared)
