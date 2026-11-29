if(NOT TARGET ctlkit::common)
    add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../common ${CMAKE_CURRENT_BINARY_DIR}/ctlkit_common)
endif()

add_library(ctl_trapezoid STATIC
    core/trapezoid.cpp
    core/plan/profile_construction.cpp
    core/evaluate/phase_reference.cpp
    solver/trapezoid_solver.cpp
    solver/solve/plan.cpp
)
add_library(ctlkit::trapezoid ALIAS ctl_trapezoid)
# Register headers with the IDE project model, including new draft headers.
file(GLOB_RECURSE ctl_trapezoid_headers CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/*.hpp")
target_sources(ctl_trapezoid PRIVATE ${ctl_trapezoid_headers})
target_include_directories(ctl_trapezoid PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../..)
target_compile_features(ctl_trapezoid PUBLIC cxx_std_17)
target_link_libraries(ctl_trapezoid PUBLIC ctlkit::common)

# Implicit multiply-add fusion makes rounding depend on how the compiler inlines each formula,
# so the same arithmetic could round differently in two call paths. Keep this library's own
# translation units on step-by-step binary32 rounding; consumers keep their own settings.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(ctl_trapezoid PRIVATE -ffp-contract=off)
endif()
