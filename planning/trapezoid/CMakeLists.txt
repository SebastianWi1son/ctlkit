if(NOT TARGET ctlkit::common)
    add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../common ${CMAKE_CURRENT_BINARY_DIR}/ctlkit_common)
endif()

add_library(ctl_trapezoid STATIC
    core/planner.cpp
    core/plan/profile_construction.cpp
    core/evaluate/phase_reference.cpp
    solver/trapezoid_solver.cpp
    solver/solve/plan.cpp
    solver/check/evaluate_numerics.cpp
    solver/check/plan_timing.cpp
    solver/check/plan_numerics.cpp
)
add_library(ctlkit::trapezoid ALIAS ctl_trapezoid)
# Register headers with the IDE project model, including new draft headers.
file(GLOB_RECURSE ctl_trapezoid_headers CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/*.hpp")
target_sources(ctl_trapezoid PRIVATE ${ctl_trapezoid_headers})
target_include_directories(ctl_trapezoid PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../..)
target_compile_features(ctl_trapezoid PUBLIC cxx_std_17)
target_link_libraries(ctl_trapezoid PUBLIC ctlkit::common)
