if(NOT TARGET ctlkit::common)
    add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../common ${CMAKE_CURRENT_BINARY_DIR}/ctlkit_common)
endif()

add_library(ctl_deadzone STATIC
    core/deadzone.cpp
    solver/check/input.cpp
)
add_library(ctlkit::deadzone ALIAS ctl_deadzone)
target_include_directories(ctl_deadzone PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../..)
target_compile_features(ctl_deadzone PUBLIC cxx_std_17)
target_link_libraries(ctl_deadzone PUBLIC ctlkit::common)
