foreach(component lpf ramp)
    if(NOT TARGET ctlkit::${component})
        add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../signal/${component}
                        ${CMAKE_CURRENT_BINARY_DIR}/ctlkit_${component})
    endif()
endforeach()

add_library(ctl_pid STATIC
    core/terms.cpp
    core/math.cpp
    solver/pid.cpp
    solver/check/configuration.cpp
)
add_library(ctlkit::pid ALIAS ctl_pid)
# Register headers with the IDE project model, including new draft headers.
file(GLOB_RECURSE ctl_pid_headers CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/*.hpp")
target_sources(ctl_pid PRIVATE ${ctl_pid_headers})
target_include_directories(ctl_pid PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
target_compile_features(ctl_pid PUBLIC cxx_std_17)
target_link_libraries(ctl_pid PUBLIC ctlkit::lpf ctlkit::ramp ctlkit::common)
