#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

add_library(snapmaker_plugin SHARED
    SnapmakerGCodeExporter.cpp
    SnapmakerGCodeExporter.hpp
    SnapmakerGCodeFirmware.cpp
    SnapmakerGCodeFirmware.hpp
    SnapmakerGCodeReader.cpp
    SnapmakerGCodeReader.hpp
    SnapmakerPlugin.cpp
    SnapmakerPlugin.hpp
)

target_compile_definitions(snapmaker_plugin PRIVATE SNAPMAKER_PLUGIN_DLL SLIC3R_PLUGIN_EXPORTS)
target_include_directories(snapmaker_plugin PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../..
)
target_link_libraries(snapmaker_plugin PRIVATE slic3r::plugin_sdk_cpp)
if (WIN32)
    target_link_libraries(snapmaker_plugin PRIVATE Slic3r)
elseif(APPLE)
    target_link_options(snapmaker_plugin PRIVATE "LINKER:-undefined,dynamic_lookup")
endif()

set_target_properties(snapmaker_plugin PROPERTIES FOLDER "plugins")
slic3r_package_plugin(snapmaker_plugin snapmaker VERSION 1.0.0
    CHANGELOG changelog.json
    NAME "Snapmaker"
    FULL_NAME "Snapmaker U1"
    DESCRIPTION "Snapmaker U1 G-code reader, firmware dialect and exporter."
)
