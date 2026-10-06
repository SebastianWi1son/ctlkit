add_library(ctl_planning STATIC
    src/smooth_planner.cpp
    src/trapezoid/planner/trapezoid_planner.cpp
    src/trapezoid/core/profile_helpers.cpp
    src/trapezoid/core/profile_helpers.hpp
    inc/planning/trapezoid/core/core.cpp
    inc/planning/trapezoid/core/math.hpp
    inc/planning/trapezoid/core/trapezoid_core.hpp
    inc/planning/trapezoid/planner/trapezoid_planner.hpp
)
add_library(ctlkit::planning ALIAS ctl_planning)
target_include_directories(ctl_planning PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/inc)
target_include_directories(ctl_planning PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/trapezoid/core)
target_compile_features(ctl_planning PUBLIC cxx_std_17)
target_link_libraries(ctl_planning PUBLIC ctlkit::signal)
