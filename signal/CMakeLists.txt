foreach(component lpf ramp deadzone signal_shared)
    if(NOT TARGET ctlkit::${component})
        if(component STREQUAL "signal_shared")
            add_subdirectory(shared)
        else()
            add_subdirectory(${component})
        endif()
    endif()
endforeach()

add_library(ctl_signal INTERFACE)
add_library(ctlkit::signal ALIAS ctl_signal)
target_link_libraries(ctl_signal INTERFACE
    ctlkit::lpf ctlkit::ramp ctlkit::deadzone ctlkit::signal_shared
)
