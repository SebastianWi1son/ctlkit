add_library(ctl_signal STATIC
    src/models/lpf/core/lpf.cpp
    src/models/ramp/core/ramp.cpp
    src/models/deadzone/core/deadzone.cpp
    src/models/lpf/solver/check/numerics.cpp
    src/models/ramp/solver/check/numerics.cpp
    src/models/deadzone/solver/check/input.cpp
    src/compatibility/check_input.cpp
    inc/signal/shared/error.hpp
    inc/signal/models/lpf/solver/check/numerics.hpp
    inc/signal/models/ramp/solver/check/numerics.hpp
    inc/signal/models/deadzone/solver/check/input.hpp
)
add_library(ctlkit::signal ALIAS ctl_signal)
target_include_directories(ctl_signal PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/inc)
target_compile_features(ctl_signal PUBLIC cxx_std_17)
