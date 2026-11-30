foreach(component lpf)
    if(NOT TARGET ctlkit::${component})
        add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../signal/${component}
                        ${CMAKE_CURRENT_BINARY_DIR}/ctlkit_${component})
    endif()
endforeach()

add_library(ctl_pid STATIC
    core/pid.cpp
    solver/pid_solver.cpp
)
add_library(ctlkit::pid ALIAS ctl_pid)
# Register headers with the IDE project model, including new draft headers.
file(GLOB_RECURSE ctl_pid_headers CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/*.hpp")
target_sources(ctl_pid PRIVATE ${ctl_pid_headers})
target_include_directories(ctl_pid PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
target_compile_features(ctl_pid PUBLIC cxx_std_17)
target_link_libraries(ctl_pid PUBLIC ctlkit::lpf ctlkit::common)

# Implicit multiply-add fusion makes rounding depend on how the compiler inlines each formula,
# so the same arithmetic could round differently in two call paths. Keep this library's own
# translation units on step-by-step binary32 rounding; consumers keep their own settings.
# The kernel also needs signed zeros. GCC reports -fno-signed-zeros through __NO_SIGNED_ZEROS__ and
# the kernel rejects it, but Clang defines no such macro, so restore signed zeros explicitly; this
# private option comes after the consumer's CMAKE_CXX_FLAGS and therefore wins.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(ctl_pid PRIVATE -ffp-contract=off -fsigned-zeros)
endif()
