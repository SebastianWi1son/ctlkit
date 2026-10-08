if(NOT TARGET ctlkit::common)
    add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../common ${CMAKE_CURRENT_BINARY_DIR}/ctlkit_common)
endif()

add_library(ctl_ramp STATIC
    core/ramp.cpp
    solver/check/numerics.cpp
)
add_library(ctlkit::ramp ALIAS ctl_ramp)
target_include_directories(ctl_ramp PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../..)
target_compile_features(ctl_ramp PUBLIC cxx_std_17)
target_link_libraries(ctl_ramp PUBLIC ctlkit::common)
