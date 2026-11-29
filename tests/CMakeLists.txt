add_executable(smoke_test smoke_test.cpp)
target_link_libraries(smoke_test PRIVATE ctlkit::ctl)
add_test(NAME smoke COMMAND smoke_test)

add_executable(pid_state_test pid_state_test.cpp)
target_link_libraries(pid_state_test PRIVATE ctlkit::ctl)
add_test(NAME pid_state COMMAND pid_state_test)

add_executable(pid_numeric_test pid_numeric_test.cpp)
target_link_libraries(pid_numeric_test PRIVATE ctlkit::pid)
add_test(NAME pid_numeric COMMAND pid_numeric_test)

add_executable(pid_solver_test pid_solver_test.cpp)
target_link_libraries(pid_solver_test PRIVATE ctlkit::pid)
add_test(NAME pid_solver COMMAND pid_solver_test)

add_executable(pid_hysteresis_test pid_hysteresis_test.cpp)
target_link_libraries(pid_hysteresis_test PRIVATE ctlkit::pid)
add_test(NAME pid_hysteresis COMMAND pid_hysteresis_test)

add_executable(pid_period_test pid_period_test.cpp)
target_link_libraries(pid_period_test PRIVATE ctlkit::pid)
add_test(NAME pid_period COMMAND pid_period_test)

add_executable(trapezoid_state_test trapezoid_state_test.cpp trapezoid_header_probe.cpp)
target_link_libraries(trapezoid_state_test PRIVATE ctlkit::planning)
add_test(NAME trapezoid_state COMMAND trapezoid_state_test)

add_executable(trapezoid_checks_test trapezoid_checks_test.cpp)
target_link_libraries(trapezoid_checks_test PRIVATE ctlkit::planning)
add_test(NAME trapezoid_checks COMMAND trapezoid_checks_test)

add_executable(trapezoid_profile_test trapezoid_profile_test.cpp)
target_link_libraries(trapezoid_profile_test PRIVATE ctlkit::planning)
add_test(NAME trapezoid_profile COMMAND trapezoid_profile_test)

add_executable(trapezoid_evaluate_test trapezoid_evaluate_test.cpp)
target_link_libraries(trapezoid_evaluate_test PRIVATE ctlkit::planning)
add_test(NAME trapezoid_evaluate COMMAND trapezoid_evaluate_test)

add_executable(trapezoid_plan_numerics_test trapezoid_plan_numerics_test.cpp)
target_link_libraries(trapezoid_plan_numerics_test PRIVATE ctlkit::planning)
add_test(NAME trapezoid_plan_numerics COMMAND trapezoid_plan_numerics_test)

# Namespace ownership and interface checks run in every compiler/standard job.
add_executable(namespace_test namespace_test.cpp public_header_probe.cpp)
target_link_libraries(namespace_test PRIVATE ctlkit::ctl)

# 黄金向量回归：期望值来自 oracle（tests/golden/*.csv），容差记录在 CSV 头部。
# 用 CONFIGURE_DEPENDS 让新增 csv 自动进构建；文件列表由 CMake 传给测试可执行文件。
file(GLOB CTLKIT_GOLDEN_CSV CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/golden/*.csv)
add_executable(golden_test golden_test.cpp)
target_link_libraries(golden_test PRIVATE ctlkit::ctl)
add_test(NAME golden COMMAND golden_test ${CTLKIT_GOLDEN_CSV})

add_executable(trapezoid_plan_timing_test trapezoid_plan_timing_test.cpp)
target_link_libraries(trapezoid_plan_timing_test PRIVATE ctlkit::planning)
add_test(NAME trapezoid_plan_timing COMMAND trapezoid_plan_timing_test)

add_executable(trapezoid_stop_residual_test trapezoid_stop_residual_test.cpp)
target_link_libraries(trapezoid_stop_residual_test PRIVATE ctlkit::planning)
add_test(NAME trapezoid_stop_residual COMMAND trapezoid_stop_residual_test)

add_executable(trapezoid_evaluate_numerics_test trapezoid_evaluate_numerics_test.cpp)
target_link_libraries(trapezoid_evaluate_numerics_test PRIVATE ctlkit::planning)
add_test(NAME trapezoid_evaluate_numerics COMMAND trapezoid_evaluate_numerics_test)

add_executable(signal_checks_test signal_checks_test.cpp)
target_link_libraries(signal_checks_test PRIVATE ctlkit::signal)
add_test(NAME signal_checks COMMAND signal_checks_test)

add_executable(signal_numerics_test signal_numerics_test.cpp)
target_link_libraries(signal_numerics_test PRIVATE ctlkit::signal)
add_test(NAME signal_numerics COMMAND signal_numerics_test)

add_executable(smooth_checks_test smooth_checks_test.cpp)
target_link_libraries(smooth_checks_test PRIVATE ctlkit::planning)
add_test(NAME smooth_checks COMMAND smooth_checks_test)

add_executable(numeric_predicates_test numeric_predicates_test.cpp)
target_link_libraries(numeric_predicates_test PRIVATE ctlkit::shared)
add_test(NAME numeric_predicates COMMAND numeric_predicates_test)

add_executable(ramp_solver_test ramp_solver_test.cpp)
target_link_libraries(ramp_solver_test PRIVATE ctlkit::ramp)
add_test(NAME ramp_solver COMMAND ramp_solver_test
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/ramp_rate_limit.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/ramp_frozen.csv)

add_executable(lpf_solver_test lpf_solver_test.cpp)
# The mutation harness compiles this fixture against a prescribed faulty filter step.
set_source_files_properties(lpf_solver_fault_test.cpp PROPERTIES HEADER_FILE_ONLY TRUE)
target_sources(lpf_solver_test PRIVATE lpf_solver_fault_test.cpp)
target_link_libraries(lpf_solver_test PRIVATE ctlkit::lpf)
# Bitwise comparisons against the spec formula need unfused binary32 operations.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(lpf_solver_test PRIVATE -ffp-contract=off)
endif()
add_test(NAME lpf_solver COMMAND lpf_solver_test
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/lpf_step.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/lpf_passthrough.csv)

add_executable(smooth_solver_test smooth_solver_test.cpp)
# The mutation harness compiles this fixture against prescribed faulty cores.
set_source_files_properties(smooth_solver_fault_test.cpp PROPERTIES HEADER_FILE_ONLY TRUE)
target_sources(smooth_solver_test PRIVATE smooth_solver_fault_test.cpp)
target_link_libraries(smooth_solver_test PRIVATE ctlkit::smooth_planner)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(smooth_solver_test PRIVATE -ffp-contract=off)
endif()
add_test(NAME smooth_solver COMMAND smooth_solver_test
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/planner_step.csv)

add_executable(deadzone_solver_test deadzone_solver_test.cpp)
set_source_files_properties(deadzone_solver_fault_test.cpp PROPERTIES HEADER_FILE_ONLY TRUE)
target_sources(deadzone_solver_test PRIVATE deadzone_solver_fault_test.cpp)
target_link_libraries(deadzone_solver_test PRIVATE ctlkit::deadzone)
add_test(NAME deadzone_solver COMMAND deadzone_solver_test
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/deadzone_soft.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/deadzone_hard.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/deadzone_disabled.csv)

add_executable(trapezoid_solver_test trapezoid_solver_test.cpp)
# The mutation harness injects prescribed faulty construction and evaluation.
set_source_files_properties(trapezoid_solver_fault_test.cpp PROPERTIES HEADER_FILE_ONLY TRUE)
target_sources(trapezoid_solver_test PRIVATE trapezoid_solver_fault_test.cpp)
target_link_libraries(trapezoid_solver_test PRIVATE ctlkit::trapezoid)
add_test(NAME trapezoid_solver COMMAND trapezoid_solver_test
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/trapezoid_cruise.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/trapezoid_cruise_negative.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/trapezoid_triangle.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/trapezoid_initial_rate.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/trapezoid_crossing.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/trapezoid_crossing_negative.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/trapezoid_crossing_shifted.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/trapezoid_braking_boundary.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/trapezoid_initial_away.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/trapezoid_stationary.csv
)

# Non-dyadic rounding, bounded duration search, and repeated retargeting.
add_executable(trapezoid_rounding_test trapezoid_rounding_test.cpp)
target_link_libraries(trapezoid_rounding_test PRIVATE ctlkit::trapezoid)
add_test(NAME trapezoid_rounding COMMAND trapezoid_rounding_test
    ${CMAKE_CURRENT_SOURCE_DIR}/golden/trapezoid_rounding/cases.csv)

# Exercise the internal numeric interface and link the normal archive.
add_executable(trapezoid_duration_selector_test trapezoid_duration_selector_test.cpp)
target_link_libraries(trapezoid_duration_selector_test PRIVATE ctlkit::trapezoid)
add_test(NAME trapezoid_duration_selector COMMAND trapezoid_duration_selector_test)

add_executable(trapezoid_replanning_test trapezoid_replanning_test.cpp)
target_link_libraries(trapezoid_replanning_test PRIVATE ctlkit::trapezoid)
add_test(NAME trapezoid_replanning COMMAND trapezoid_replanning_test)

add_executable(pid_back_calculation_test pid_back_calculation_test.cpp)
target_link_libraries(pid_back_calculation_test PRIVATE ctlkit::pid)
add_test(NAME pid_back_calculation COMMAND pid_back_calculation_test)

add_executable(pid_tracking_test pid_tracking_test.cpp)
target_link_libraries(pid_tracking_test PRIVATE ctlkit::pid)
add_test(NAME pid_tracking COMMAND pid_tracking_test)

file(GLOB CTLKIT_PID_SNAPSHOT_CSV CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/golden/pid_snapshot/*.csv)
add_executable(pid_snapshot_test pid_snapshot_test.cpp)
target_link_libraries(pid_snapshot_test PRIVATE ctlkit::pid)
add_test(NAME pid_snapshot COMMAND pid_snapshot_test ${CTLKIT_PID_SNAPSHOT_CSV})

add_executable(pid_checkpoint_test pid_checkpoint_test.cpp)
target_link_libraries(pid_checkpoint_test PRIVATE ctlkit::pid)
add_test(NAME pid_checkpoint COMMAND pid_checkpoint_test)

add_executable(pid_coefficient_test pid_coefficient_test.cpp)
target_link_libraries(pid_coefficient_test PRIVATE ctlkit::pid)
# The spec-formula model must round each operation like the library (see pid/CMakeLists.txt).
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(pid_coefficient_test PRIVATE -ffp-contract=off)
endif()
add_test(NAME pid_coefficient COMMAND pid_coefficient_test)

add_executable(pid_diagnostics_test pid_diagnostics_test.cpp)
target_link_libraries(pid_diagnostics_test PRIVATE ctlkit::pid)
add_test(NAME pid_diagnostics COMMAND pid_diagnostics_test ${CTLKIT_PID_SNAPSHOT_CSV})
