#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

add_library(dense_infill_plugin SHARED
    DenseInfill.cpp
    DenseInfill.hpp
)

target_compile_definitions(dense_infill_plugin PRIVATE DENSE_INFILL_PLUGIN_DLL SLIC3R_PLUGIN_EXPORTS)
target_include_directories(dense_infill_plugin PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../..
)
if (WIN32)
    target_link_libraries(dense_infill_plugin PRIVATE Slic3r)
else()
    target_link_libraries(dense_infill_plugin PRIVATE slic3r::plugin_sdk_cpp)
    if(APPLE)
        target_link_options(dense_infill_plugin PRIVATE "LINKER:-undefined,dynamic_lookup")
    endif()
endif()

set_target_properties(dense_infill_plugin PROPERTIES
    FOLDER "plugins"
)

slic3r_package_plugin(
    dense_infill_plugin
    dense_infill
    VERSION 1.0.8
    CHANGELOG changelog.json
    NAME "Dense infill"
    FULL_NAME "Dense infill"
    DESCRIPTION "Generate and order denser infill below upper solid surfaces."
)
