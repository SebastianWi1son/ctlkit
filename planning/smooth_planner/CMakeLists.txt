foreach(component lpf ramp)
    if(NOT TARGET ctlkit::${component})
        add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../signal/${component}
                        ${CMAKE_CURRENT_BINARY_DIR}/ctlkit_${component})
    endif()
endforeach()

add_library(ctl_smooth_planner INTERFACE)
add_library(ctlkit::smooth_planner ALIAS ctl_smooth_planner)
target_include_directories(ctl_smooth_planner INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/../..)
target_compile_features(ctl_smooth_planner INTERFACE cxx_std_17)
target_link_libraries(ctl_smooth_planner INTERFACE ctlkit::lpf ctlkit::ramp ctlkit::common)
