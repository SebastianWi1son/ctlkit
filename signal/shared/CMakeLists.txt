if(NOT TARGET ctlkit::common)
    add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../common ${CMAKE_CURRENT_BINARY_DIR}/ctlkit_common)
endif()

add_library(ctl_signal_shared STATIC input_checks.cpp)
add_library(ctlkit::signal_shared ALIAS ctl_signal_shared)
target_include_directories(ctl_signal_shared PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../..)
target_compile_features(ctl_signal_shared PUBLIC cxx_std_17)
target_link_libraries(ctl_signal_shared PUBLIC ctlkit::common)
