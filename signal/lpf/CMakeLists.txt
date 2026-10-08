if(NOT TARGET ctlkit::common)
    add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../common ${CMAKE_CURRENT_BINARY_DIR}/ctlkit_common)
endif()

add_library(ctl_lpf INTERFACE)
add_library(ctlkit::lpf ALIAS ctl_lpf)
# Register headers with the IDE project model, including new draft headers.
file(GLOB_RECURSE ctl_lpf_headers CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/*.hpp")
target_sources(ctl_lpf INTERFACE ${ctl_lpf_headers})
target_include_directories(ctl_lpf INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/../..)
target_compile_features(ctl_lpf INTERFACE cxx_std_17)
target_link_libraries(ctl_lpf INTERFACE ctlkit::common)
