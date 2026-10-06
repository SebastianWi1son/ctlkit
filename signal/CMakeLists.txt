add_library(ctl_signal STATIC src/lpf.cpp src/ramp.cpp src/deadzone.cpp
    src/solver/check/numerics.cpp
    src/solver/check/input.cpp
    inc/signal/solver/contracts/error.hpp
    inc/signal/solver/check/input.hpp
    inc/signal/solver/check/numerics.hpp)
add_library(ctlkit::signal ALIAS ctl_signal)
target_include_directories(ctl_signal PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/inc)
target_compile_features(ctl_signal PUBLIC cxx_std_17)
