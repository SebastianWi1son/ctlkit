if(NOT TARGET ctlkit::common)
    add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../common ${CMAKE_CURRENT_BINARY_DIR}/ctlkit_common)
endif()

add_library(ctl_trapezoid STATIC
    core/planner.cpp
    core/plan/profile_construction.cpp
    core/evaluate/phase_reference.cpp
    solver/check/braking_span.cpp
    solver/check/configuration.cpp
    solver/check/input.cpp
    solver/check/profile.cpp
    solver/check/evaluate_numerics.cpp
    solver/check/evaluate.cpp
    solver/check/plan_timing.cpp
    solver/check/plan_numerics.cpp
    solver/solve/target_decision.cpp
    core/contracts/reference_state.hpp
    core/contracts/constraints.hpp
    core/contracts/profile.hpp
    core/math/math.hpp
    core/planner.hpp
    core/plan/profile_construction.hpp
    core/evaluate/phase_reference.hpp
    solver/contracts/policy.hpp
    solver/contracts/error.hpp
    solver/contracts/result.hpp
    solver/check/braking_span.hpp
    solver/check/configuration.hpp
    solver/check/input.hpp
    solver/check/profile.hpp
    solver/check/evaluate_numerics.hpp
    solver/check/evaluate.hpp
    solver/check/plan_numerics.hpp
    solver/solve/target_decision.hpp
    solver/solver.hpp
)
add_library(ctlkit::trapezoid ALIAS ctl_trapezoid)
target_include_directories(ctl_trapezoid PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../..)
target_compile_features(ctl_trapezoid PUBLIC cxx_std_17)
target_link_libraries(ctl_trapezoid PUBLIC ctlkit::common)
