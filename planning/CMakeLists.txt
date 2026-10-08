foreach(component smooth_planner trapezoid)
    if(NOT TARGET ctlkit::${component})
        add_subdirectory(${component})
    endif()
endforeach()

add_library(ctl_planning INTERFACE)
add_library(ctlkit::planning ALIAS ctl_planning)
target_link_libraries(ctl_planning INTERFACE ctlkit::smooth_planner ctlkit::trapezoid)
