cmake_minimum_required(VERSION 3.16)

# 版本唯一事实源 = version.hpp。
file(STRINGS version.hpp _ctlkit_vm REGEX "^#define CTL_VERSION_MAJOR +[0-9]+")
file(STRINGS version.hpp _ctlkit_vn REGEX "^#define CTL_VERSION_MINOR +[0-9]+")
file(STRINGS version.hpp _ctlkit_vp REGEX "^#define CTL_VERSION_PATCH +[0-9]+")
string(REGEX REPLACE "[^0-9]" "" _ctlkit_vm "${_ctlkit_vm}")
string(REGEX REPLACE "[^0-9]" "" _ctlkit_vn "${_ctlkit_vn}")
string(REGEX REPLACE "[^0-9]" "" _ctlkit_vp "${_ctlkit_vp}")
project(ctlkit VERSION ${_ctlkit_vm}.${_ctlkit_vn}.${_ctlkit_vp} LANGUAGES CXX)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
endif()

# ctlkit —— 嵌入式实时控制原语（上游库）
# 本 CMake 面向主机端：构建静态库 + 跑单测/示例。
# 嵌入式下游消费方式见 README「下游消费方式」。

add_subdirectory(common)
add_subdirectory(signal)
add_subdirectory(pid)
add_subdirectory(planning)

add_library(ctl INTERFACE)
add_library(ctlkit::ctl ALIAS ctl)
target_link_libraries(ctl INTERFACE ctlkit::pid ctlkit::signal ctlkit::planning)
target_include_directories(ctl INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    foreach(module_target ctl_lpf ctl_ramp ctl_deadzone ctl_signal_shared
                          ctl_pid ctl_smooth_planner ctl_trapezoid)
        target_compile_options(${module_target} PRIVATE -Wall -Wextra)
    endforeach()
endif()

# 仅在作为顶层项目时构建测试/示例（被 add_subdirectory 引入时安静）
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    option(CTLKIT_BUILD_TESTS "Build host tests" ON)
    option(CTLKIT_BUILD_EXAMPLES "Build examples" ON)

    if(CTLKIT_BUILD_TESTS)
        enable_testing()
        add_subdirectory(tests)
    endif()

    if(CTLKIT_BUILD_EXAMPLES)
        add_subdirectory(examples)
    endif()
endif()
