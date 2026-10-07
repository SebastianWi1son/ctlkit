# Also supports a consumer adding only the signal subdirectory.
if(NOT TARGET ctlkit::shared)
    add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../common ${CMAKE_CURRENT_BINARY_DIR}/ctlkit_shared)
endif()

add_library(ctl_signal STATIC
    lpf/core/lpf.cpp
    ramp/core/ramp.cpp
    deadzone/core/deadzone.cpp
    lpf/solver/check/numerics.cpp
    ramp/solver/check/numerics.cpp
    deadzone/solver/check/input.cpp
    shared/input_checks.cpp
    shared/error.hpp
    shared/input_checks.hpp
    lpf/solver/check/numerics.hpp
    ramp/solver/check/numerics.hpp
    deadzone/solver/check/input.hpp
)
add_library(ctlkit::signal ALIAS ctl_signal)
target_include_directories(ctl_signal PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
target_compile_features(ctl_signal PUBLIC cxx_std_17)
target_link_libraries(ctl_signal PUBLIC ctlkit::shared)
