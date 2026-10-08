add_library(ctl_shared INTERFACE)
add_library(ctlkit::common ALIAS ctl_shared)
add_library(ctlkit::shared ALIAS ctl_shared)
# Register headers with the IDE project model, including new draft headers.
file(GLOB_RECURSE ctl_shared_headers CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/*.hpp")
target_sources(ctl_shared INTERFACE ${ctl_shared_headers})
target_include_directories(ctl_shared INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/..)
target_compile_features(ctl_shared INTERFACE cxx_std_17)
