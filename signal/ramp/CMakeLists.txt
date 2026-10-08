if(NOT TARGET ctlkit::common)
    add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../common ${CMAKE_CURRENT_BINARY_DIR}/ctlkit_common)
endif()

add_library(ctl_ramp INTERFACE)
add_library(ctlkit::ramp ALIAS ctl_ramp)
# Register headers with the IDE project model, including new draft headers.
file(GLOB_RECURSE ctl_ramp_headers CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/*.hpp")
target_sources(ctl_ramp INTERFACE ${ctl_ramp_headers})
target_include_directories(ctl_ramp INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/../..)
target_compile_features(ctl_ramp INTERFACE cxx_std_17)
target_link_libraries(ctl_ramp INTERFACE ctlkit::common)
