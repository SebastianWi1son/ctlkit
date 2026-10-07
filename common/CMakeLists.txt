add_library(ctl_shared INTERFACE)
add_library(ctlkit::shared ALIAS ctl_shared)
target_include_directories(ctl_shared INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/..)
target_compile_features(ctl_shared INTERFACE cxx_std_17)
