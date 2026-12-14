#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

# Stage each plugin separately. Native libraries go in bin/<target> and Python
# scripts stay at the root of universal packages in resources/plugins. Both package
# and slicer versions are embedded in the filename and version.ini because a
# plugin may evolve independently from the application that can load it. On
# Windows the same values are also embedded into the DLL VERSIONINFO, so the
# repository can recover a package version even when version.ini is missing.
#
# A plugin with its own release cycle declares everything in its CMakeLists:
# slic3r_package_plugin(my_target my_id VERSION 1.2.0
#     NAME "My plugin" DESCRIPTION "What the plugin does.")
# VERSION is optional. Without it, the package uses the slicer's four-part
# numeric version; the slicer SemVer is informational. ABI compatibility is
# generated from the compiled library's static header-version record.
# INTERNAL marks runtime infrastructure that may register no user-selectable
# plugin id. It does not hide the package from installation or update tools.
# BUNDLED_EXACT marks system infrastructure whose exact shipped version is
# selected automatically at startup and cannot be managed by the updater.
# CHANGELOG names an optional versioned JSON file, validated before archiving.
# FILES lists common files or directories relative to the library output.
# PRIVATE_LIBRARIES copies each shared library target's real file beside the plugin.
# On Unix the author must supply any additional version aliases needed by the loader.

set(_SLIC3R_PLUGIN_PACKAGE_CMAKE_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}")
find_package(Python3 COMPONENTS Interpreter REQUIRED)

# Probe the actual compiler, including cross-compilation and Visual Studio's selected platform.
include(CheckCXXSourceCompiles)
if (NOT TARGET slic3r_plugin_profile)
    # These probes are cached across configure runs. The compiler target can change.
    unset(SLIC3R_PLUGIN_X64 CACHE)
    unset(SLIC3R_PLUGIN_ARM64 CACHE)
endif()
list(LENGTH CMAKE_OSX_ARCHITECTURES _architecture_count)
if (_architecture_count GREATER 1 OR CMAKE_VS_PLATFORM_NAME STREQUAL "ARM64EC")
    message(FATAL_ERROR "Plugin packages require one x86_64 or arm64 target, not ARM64EC or multiple architectures")
endif()
check_cxx_source_compiles("
#if defined(_M_ARM64EC) || !(defined(_M_X64) || defined(__x86_64__))
#error Not x86_64
#endif
int main() { return 0; }" SLIC3R_PLUGIN_X64)
check_cxx_source_compiles("
#if defined(_M_ARM64EC) || !(defined(_M_ARM64) || defined(__aarch64__))
#error Not arm64
#endif
int main() { return 0; }" SLIC3R_PLUGIN_ARM64)
if (SLIC3R_PLUGIN_X64 AND NOT SLIC3R_PLUGIN_ARM64)
    set(_cpu x86_64)
elseif (SLIC3R_PLUGIN_ARM64 AND NOT SLIC3R_PLUGIN_X64)
    set(_cpu arm64)
else()
    message(FATAL_ERROR "Unsupported plugin compiler target")
endif()
if (CMAKE_SYSTEM_NAME STREQUAL "Darwin")
    set(_os macos)
elseif (CMAKE_SYSTEM_NAME MATCHES "^(Linux|Windows)$")
    string(TOLOWER "${CMAKE_SYSTEM_NAME}" _os)
else()
    message(FATAL_ERROR "Unsupported plugin system: ${CMAKE_SYSTEM_NAME}")
endif()
set(SLIC3R_PLUGIN_TARGET "${_os}_${_cpu}")
set(_image_arch "${_cpu}" PARENT_SCOPE)

if (NOT TARGET slic3r_plugin_profile)
    add_custom_target(slic3r_plugin_profile
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${SLIC3R_BUILD_RESOURCES_DIR}/plugins"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${SLIC3R_GENERATED_DEFAULT_ACTIVATED_FILE}"
            "${SLIC3R_BUILD_RESOURCES_DIR}/plugins/default_activated.ini"
        DEPENDS Slic3r VERBATIM)
endif()

# Convert a SemVer-like package version to the four integer fields required by
# the Windows resource compiler. Pre-release/build suffixes remain available in
# the string metadata but cannot be represented in FILEVERSION.
function(_slic3r_plugin_numeric_version output_variable package_version)
    if (NOT package_version MATCHES "^([0-9]+)(\\.([0-9]+))?(\\.([0-9]+))?(\\.([0-9]+))?([-+].*)?$")
        message(FATAL_ERROR
            "Plugin version '${package_version}' has no Windows-compatible numeric version core")
    endif()

    set(_components "${CMAKE_MATCH_1}" "${CMAKE_MATCH_3}" "${CMAKE_MATCH_5}" "${CMAKE_MATCH_7}")
    set(_normalized_components)
    foreach(_component IN LISTS _components)
        if (_component STREQUAL "")
            set(_component 0)
        endif()
        if (_component GREATER 65535)
            message(FATAL_ERROR
                "Plugin version '${package_version}' contains component '${_component}', but Windows VERSIONINFO components cannot exceed 65535")
        endif()
        list(APPEND _normalized_components "${_component}")
    endforeach()
    string(REPLACE ";" "," _numeric_version "${_normalized_components}")
    set(${output_variable} "${_numeric_version}" PARENT_SCOPE)
endfunction()

# Escape package text before configure_file places it inside a quoted C++ or
# Windows resource string.
function(_slic3r_plugin_quoted_string output_variable input_value)
    set(_escaped "${input_value}")
    string(REPLACE "\\" "\\\\" _escaped "${_escaped}")
    string(REPLACE "\"" "\\\"" _escaped "${_escaped}")
    string(REPLACE "\r" " " _escaped "${_escaped}")
    string(REPLACE "\n" " " _escaped "${_escaped}")
    set(${output_variable} "${_escaped}" PARENT_SCOPE)
endfunction()

macro(_slic3r_plugin_metadata variant product)
    set(_plugin_binary_directory "${CMAKE_CURRENT_BINARY_DIR}")
    set(_package_directory "${_plugin_binary_directory}/${package_name}-$<CONFIG>-package")
    set(_description "${_plugin_binary_directory}/${package_name}-$<CONFIG>-description.ini")
    set(_version_file "${_plugin_binary_directory}/${package_name}-$<CONFIG>-version.ini")
    set(_slicer_version "${SLIC3R_VERSION_FULL}")
    set(_package_version "${SLIC3R_RC_VERSION_DOTS}")
    if (PACKAGE_VERSION)
        set(_package_version "${PACKAGE_VERSION}")
    endif()
    set(_package_display_name "${package_name}")
    if (PACKAGE_NAME)
        set(_package_display_name "${PACKAGE_NAME}")
    endif()
    set(_package_full_name "${_package_display_name}")
    if (PACKAGE_FULL_NAME)
        set(_package_full_name "${PACKAGE_FULL_NAME}")
    endif()
    set(_package_file_description "${PACKAGE_DESCRIPTION}")
    if (NOT _package_file_description)
        set(_package_file_description "${_package_full_name}")
    endif()
    if (PACKAGE_INTERNAL)
        set(_package_internal 1)
    else()
        set(_package_internal 0)
    endif()
    if (PACKAGE_BUNDLED_EXACT)
        set(_package_bundled_exact 1)
        set_property(GLOBAL APPEND PROPERTY SLIC3R_BUNDLED_EXACT_PLUGIN_PACKAGES
            "${package_name}|${_package_version}|${_slicer_version}")
    else()
        set(_package_bundled_exact 0)
    endif()
    set(_archive "${SLIC3R_BUILD_RESOURCES_DIR}/plugins/${package_name}_${_package_version}_${_slicer_version}_${variant}.zip")
    set(_package_contents description.ini version.ini)
    set(_changelog_commands)
    if (PACKAGE_CHANGELOG)
        get_filename_component(_changelog "${PACKAGE_CHANGELOG}" ABSOLUTE BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
        list(APPEND _package_contents "changelog.json")
        list(APPEND _changelog_commands
            COMMAND "${Python3_EXECUTABLE}" "${_SLIC3R_PLUGIN_PACKAGE_CMAKE_DIRECTORY}/package_plugin_changelog.py"
                --source "${_changelog}" --output "${_package_directory}/changelog.json")
    endif()
    # Keep the generated default profile aligned with the packages built by
    # this CMake configuration. Package and slicer versions are independent.
    set_property(GLOBAL APPEND PROPERTY SLIC3R_DEFAULT_PLUGIN_PACKAGES
        "${package_name}|${_package_version}|${_slicer_version}|${product}")
    set(_locale_commands)
    if (EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/locale")
        list(APPEND _package_contents locale)
        list(APPEND _locale_commands
            COMMAND "${CMAKE_COMMAND}" -E copy_directory
                "${CMAKE_CURRENT_SOURCE_DIR}/locale" "${_package_directory}/locale")
    endif()

    file(GENERATE OUTPUT "${_description}" CONTENT
        "[plugin]\nid = ${package_name}\nname = ${_package_display_name}\nfull_name = ${_package_full_name}\ndescription = ${PACKAGE_DESCRIPTION}\nconfig_update_rest = ${PACKAGE_UPDATE_REST}\nslicer = SuperSlicer\ninternal = ${_package_internal}\nbundled_exact = ${_package_bundled_exact}\n")
    file(GENERATE OUTPUT "${_version_file}" CONTENT
        "[plugin]\npackage_version = ${_package_version}\nslicer_version = ${_slicer_version}\n")

    # Use fixed ZIP dates and permissions for Unix builds and universal variants
    # so rebuilding plugin_packages before publication matches staging.
    if(UNIX OR "${variant}" STREQUAL "universal")
        set(_archive_commands COMMAND "${Python3_EXECUTABLE}" -B
            "${_SLIC3R_PLUGIN_PACKAGE_CMAKE_DIRECTORY}/package_python_zip.py"
            "${_package_directory}" "${_archive}" ${_package_contents} ${_payload})
    else()
        set(_archive_commands COMMAND "${CMAKE_COMMAND}" -E chdir "${_package_directory}"
            "${CMAKE_COMMAND}" -E tar cf "${_archive}" --format=zip -- ${_package_contents} ${_payload})
    endif()
    list(APPEND _archive_commands
        COMMAND "${CMAKE_COMMAND}" "-DARCHIVE=${_archive}"
            "-DRECORD=${_plugin_binary_directory}/${target}-$<CONFIG>-archive.txt"
            -P "${_SLIC3R_PLUGIN_PACKAGE_CMAKE_DIRECTORY}/RecordPluginArchive.cmake")
endmacro()

function(slic3r_package_plugin target package_name)
    cmake_parse_arguments(PACKAGE "INTERNAL;BUNDLED_EXACT" "VERSION;UPDATE_REST;NAME;FULL_NAME;DESCRIPTION;CHANGELOG" "FILES;PRIVATE_LIBRARIES" ${ARGN})
    set(_payload bin ${PACKAGE_FILES} ${PACKAGE_UNPARSED_ARGUMENTS})
    _slic3r_plugin_metadata("${SLIC3R_PLUGIN_TARGET}" "$<TARGET_FILE:${target}>")
    if (PACKAGE_CHANGELOG)
        list(APPEND _changelog_commands COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${_package_directory}/changelog.json" "$<TARGET_FILE_DIR:${target}>/changelog.json")
    endif()
    if (_locale_commands)
        list(APPEND _locale_commands COMMAND "${CMAKE_COMMAND}" -E copy_directory
            "${_package_directory}/locale" "$<TARGET_FILE_DIR:${target}>/locale")
    endif()

    # Every native platform receives the same searchable metadata record. It is
    # an independent fallback when version.ini is missing and does not require
    # the host to load untrusted plugin code.
    string(LENGTH "${_package_version}" _package_version_length)
    string(LENGTH "${_slicer_version}" _slicer_version_length)
    if (_package_version_length GREATER_EQUAL 64 OR _slicer_version_length GREATER_EQUAL 64)
        message(FATAL_ERROR
            "Plugin '${package_name}' versions must fit in the 63-byte binary metadata fields")
    endif()
    _slic3r_plugin_quoted_string(PLUGIN_BINARY_PACKAGE_VERSION "${_package_version}")
    _slic3r_plugin_quoted_string(PLUGIN_BINARY_SLICER_VERSION "${_slicer_version}")
    set(_binary_metadata_source "${_plugin_binary_directory}/${package_name}-binary-metadata.cpp")
    configure_file(
        "${_SLIC3R_PLUGIN_PACKAGE_CMAKE_DIRECTORY}/PluginBinaryMetadata.cpp.in"
        "${_binary_metadata_source}"
        @ONLY)
    target_sources(${target} PRIVATE "${_binary_metadata_source}")

    # The cache treats native metadata as an independent version source. Build
    # it from the same resolved values as version.ini to prevent disagreement
    # between the archive name, the sidecar file and the DLL itself.
    if (WIN32)
        _slic3r_plugin_numeric_version(PLUGIN_RC_NUMERIC_VERSION "${_package_version}")
        set(PLUGIN_RC_PACKAGE_VERSION "${PLUGIN_BINARY_PACKAGE_VERSION}")
        set(PLUGIN_RC_SLICER_VERSION "${PLUGIN_BINARY_SLICER_VERSION}")
        _slic3r_plugin_quoted_string(PLUGIN_RC_PRODUCT_NAME "${_package_full_name}")
        _slic3r_plugin_quoted_string(PLUGIN_RC_FILE_DESCRIPTION "${_package_file_description}")
        _slic3r_plugin_quoted_string(PLUGIN_RC_INTERNAL_NAME "${package_name}")
        set(_resource_file "${_plugin_binary_directory}/${package_name}-version.rc")
        configure_file(
            "${_SLIC3R_PLUGIN_PACKAGE_CMAKE_DIRECTORY}/PluginVersion.rc.in"
            "${_resource_file}"
            @ONLY)
        target_sources(${target} PRIVATE "${_resource_file}")
    endif()

    set_target_properties(${target} PROPERTIES
        OUTPUT_NAME "plugin"
        PREFIX ""
        SLIC3R_PLUGIN_PACKAGE_VERSION "${_package_version}"
        SLIC3R_PLUGIN_SLICER_VERSION "${_slicer_version}"
        SLIC3R_PLUGIN_ARCHIVE "${_archive}"
    )

    set(_abi_extra_args)
    get_target_property(_abi_extra ${target} SLIC3R_PLUGIN_EXTRA_ABI)
    if (_abi_extra)
        list(APPEND _abi_extra_args --abi "${_abi_extra}")
        set_property(TARGET ${target} APPEND PROPERTY LINK_DEPENDS "${_abi_extra}")
    endif()
    set_property(TARGET ${target} APPEND PROPERTY LINK_DEPENDS
        "${_SLIC3R_PLUGIN_PACKAGE_CMAKE_DIRECTORY}/write_plugin_abi_manifest.py")
    # A separate target refreshes resources even when Visual Studio skips linking.
    set(_resources)
    foreach(_file IN LISTS PACKAGE_FILES PACKAGE_UNPARSED_ARGUMENTS)
        get_filename_component(_parent "${_file}" DIRECTORY)
        list(APPEND _resources COMMAND "${CMAKE_COMMAND}"
            "-DSOURCE=$<TARGET_FILE_DIR:${target}>/${_file}" "-DDESTINATION=${_package_directory}/${_parent}"
            -P "${_SLIC3R_PLUGIN_PACKAGE_CMAKE_DIRECTORY}/CopyPluginResource.cmake")
    endforeach()
    foreach(_library IN LISTS PACKAGE_PRIVATE_LIBRARIES)
        list(APPEND _resources COMMAND "${CMAKE_COMMAND}" -E copy
            "$<TARGET_FILE:${_library}>" "${_package_directory}/bin/${SLIC3R_PLUGIN_TARGET}/")
    endforeach()
    add_custom_target(${target}_package ALL
        COMMAND "${CMAKE_COMMAND}" -E remove_directory "${_package_directory}"
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${_package_directory}/bin/${SLIC3R_PLUGIN_TARGET}"
        COMMAND "${CMAKE_COMMAND}" -E copy "$<TARGET_FILE:${target}>" "${_package_directory}/bin/${SLIC3R_PLUGIN_TARGET}/"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${_description}"
            "$<TARGET_FILE_DIR:${target}>/description.ini"
        COMMAND "${Python3_EXECUTABLE}" "${_SLIC3R_PLUGIN_PACKAGE_CMAKE_DIRECTORY}/write_plugin_abi_manifest.py"
            --base "${_version_file}" --binary "$<TARGET_FILE:${target}>"
            ${_abi_extra_args}
            --output "$<TARGET_FILE_DIR:${target}>/version.ini"
        COMMAND "${CMAKE_COMMAND}" -E copy "$<TARGET_FILE_DIR:${target}>/description.ini"
            "$<TARGET_FILE_DIR:${target}>/version.ini" "${_package_directory}/"
        ${_resources}
        ${_locale_commands}
        ${_changelog_commands}
        ${_archive_commands}
        DEPENDS ${target} slic3r_plugin_profile ${PACKAGE_PRIVATE_LIBRARIES}
        COMMENT "Packaging plugin ${package_name}"
        VERBATIM
    )
    set_property(GLOBAL APPEND PROPERTY SLIC3R_PLUGIN_PACKAGE_TARGETS ${target}_package)
endfunction()

# Package one Python entry point exactly like a native plugin package, except
# that plugin.py is the executable payload instead of a shared library. The
# Python bridge discovers the installed package beside native packages, so the
# package remains independently installable, removable and visible to the
# updater without embedding it inside the bridge DLL.
function(slic3r_package_python_plugin target package_name entry_file)
    cmake_parse_arguments(PACKAGE "INTERNAL;BUNDLED_EXACT" "VERSION;UPDATE_REST;NAME;FULL_NAME;DESCRIPTION;CHANGELOG" "" ${ARGN})
    get_filename_component(_entry_file "${entry_file}" ABSOLUTE BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
    if (NOT EXISTS "${_entry_file}")
        message(FATAL_ERROR "Python plugin '${package_name}' entry '${_entry_file}' does not exist")
    endif()

    # The analyzer follows local imports recursively. Depending on all Python
    # sources in this plugin source tree guarantees that changing an imported
    # helper republishes the manifest even though CMake cannot see the AST edge.
    file(GLOB_RECURSE _python_plugin_local_sources CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/*.py"
    )

    set(_payload plugin.py)
    _slic3r_plugin_metadata(universal "${_entry_file}")
    set(_python_abi_file "${CMAKE_CURRENT_BINARY_DIR}/${package_name}-$<CONFIG>-python-abi.ini")

    # Recreate the staging directory on every package build. This prevents a
    # renamed or removed source file from surviving in a later archive.
    add_custom_target(${target} ALL
        COMMAND "${CMAKE_COMMAND}" -E remove_directory "${_package_directory}"
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${_package_directory}"
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${SLIC3R_BUILD_RESOURCES_DIR}/plugins"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${_entry_file}" "${_package_directory}/plugin.py"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${_description}" "${_package_directory}/description.ini"
        COMMAND "${Python3_EXECUTABLE}" "${SLIC3R_PYTHON_API_DIR}/generate_python_plugin_abi.py"
            --entry "${_entry_file}"
            --source-root "${CMAKE_CURRENT_SOURCE_DIR}"
            --runtime-root "${SLIC3R_PYTHON_API_DIR}"
            --catalog "${SLIC3R_PYTHON_ABI_CATALOG}"
            --output "${_python_abi_file}"
        COMMAND "${Python3_EXECUTABLE}" "${_SLIC3R_PLUGIN_PACKAGE_CMAKE_DIRECTORY}/write_plugin_abi_manifest.py"
            --base "${_version_file}" --abi "${_python_abi_file}"
            --output "${_package_directory}/version.ini"
        ${_locale_commands}
        ${_changelog_commands}
        ${_archive_commands}
        COMMENT "Packaging Python plugin ${package_name}"
        DEPENDS
            "${_entry_file}"
            "${SLIC3R_PYTHON_API_DIR}/generate_python_plugin_abi.py"
            "${SLIC3R_PYTHON_API_DIR}/slic3r_abi.py"
            "${SLIC3R_PYTHON_API_DIR}/slic3r_api.py"
            ${SLIC3R_PYTHON_RUNTIME_SOURCES}
            ${_python_plugin_local_sources}
            "${SLIC3R_PYTHON_ABI_CATALOG}"
        VERBATIM
    )
    add_dependencies(${target} slic3r_python_api_generated slic3r_plugin_profile)
    set_target_properties(${target} PROPERTIES
        FOLDER "plugins"
        SLIC3R_PLUGIN_PACKAGE_VERSION "${_package_version}"
        SLIC3R_PLUGIN_SLICER_VERSION "${_slicer_version}"
        SLIC3R_PLUGIN_PACKAGE_DIRECTORY "${_package_directory}"
    )
    set_property(GLOBAL APPEND PROPERTY SLIC3R_PLUGIN_PACKAGE_TARGETS ${target})
endfunction()
