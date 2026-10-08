if(NOT TARGET ctlkit::common)
    add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../common ${CMAKE_CURRENT_BINARY_DIR}/ctlkit_common)
endif()

add_library(ctl_lpf STATIC
    core/lpf.cpp
    solver/check/numerics.cpp
)
add_library(ctlkit::lpf ALIAS ctl_lpf)
target_include_directories(ctl_lpf PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../..)
target_compile_features(ctl_lpf PUBLIC cxx_std_17)
target_link_libraries(ctl_lpf PUBLIC ctlkit::common)
