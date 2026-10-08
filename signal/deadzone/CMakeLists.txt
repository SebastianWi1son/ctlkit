if(NOT TARGET ctlkit::common)
    add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../common ${CMAKE_CURRENT_BINARY_DIR}/ctlkit_common)
endif()

add_library(ctl_deadzone INTERFACE)
add_library(ctlkit::deadzone ALIAS ctl_deadzone)
# Register headers with the IDE project model, including new draft headers.
file(GLOB_RECURSE ctl_deadzone_headers CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/*.hpp")
target_sources(ctl_deadzone INTERFACE ${ctl_deadzone_headers})
target_include_directories(ctl_deadzone INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/../..)
target_compile_features(ctl_deadzone INTERFACE cxx_std_17)
target_link_libraries(ctl_deadzone INTERFACE ctlkit::common)
