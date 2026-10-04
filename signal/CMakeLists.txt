add_library(ctl_signal STATIC src/lpf.cpp src/ramp.cpp src/deadzone.cpp)
add_library(ctlkit::signal ALIAS ctl_signal)
target_include_directories(ctl_signal PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/inc)
target_compile_features(ctl_signal PUBLIC cxx_std_17)
