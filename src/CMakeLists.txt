cmake_minimum_required(VERSION 3.13)
project(Slic3r-native)

# fix macos-15-intel's clang bug with angelscript
if(APPLE AND CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64")
    add_compile_definitions(AS_MAX_PORTABILITY)
endif()

add_subdirectory(build-utils)
if (NOT APPLE)
    add_subdirectory(test-utils)
endif ()
add_subdirectory(admesh)
add_subdirectory(avrdude)
# boost/nowide
add_subdirectory(boost)
add_subdirectory(clipper)
add_subdirectory(miniz)
add_subdirectory(glu-libtess)
add_subdirectory(semver)
add_subdirectory(libigl)
add_subdirectory(hints)
add_subdirectory(qoi)
add_subdirectory(libnest2d)
add_subdirectory(quickdigest5)

find_package(Qhull 7.2 REQUIRED)
add_library(qhull INTERFACE)
if(SLIC3R_STATIC)
    slic3r_remap_configs("Qhull::qhullcpp;Qhull::qhullstatic_r" RelWithDebInfo Release)
    target_link_libraries(qhull INTERFACE Qhull::qhullcpp Qhull::qhullstatic_r)
else()
    slic3r_remap_configs("Qhull::qhullcpp;Qhull::qhull_r" RelWithDebInfo Release)
    target_link_libraries(qhull INTERFACE Qhull::qhullcpp Qhull::qhull_r)
endif()

add_subdirectory(libslic3r)

if (SLIC3R_ENABLE_FORMAT_STEP)
    add_subdirectory(occt_wrapper)
endif ()

if (SLIC3R_GUI)
    add_subdirectory(imgui)
    add_subdirectory(hidapi)
    include_directories(hidapi/include)
    add_subdirectory(exif)
    include_directories(exif/include)
    add_subdirectory(angelscript)
    # include_directories(angelscript/include)

    if(WIN32)
        message(STATUS "WXWIN environment set to: $ENV{WXWIN}")
    elseif(UNIX)
        set(wxWidgets_USE_UNICODE ON)
        if(SLIC3R_STATIC)
            set(wxWidgets_USE_STATIC ON)
        else()
            set(wxWidgets_USE_STATIC OFF)
        endif()
    endif()

    if (CMAKE_SYSTEM_NAME STREQUAL "Linux")
        set (wxWidgets_CONFIG_OPTIONS "--toolkit=gtk${SLIC3R_GTK}")
            endif ()
    if(WIN32)
        find_package(wxWidgets 3.2 MODULE REQUIRED COMPONENTS base core adv html gl stc scintilla)
    else()
        find_package(wxWidgets 3.2 MODULE REQUIRED COMPONENTS base core adv html gl stc)
    endif()

    include(${wxWidgets_USE_FILE})

    slic3r_remap_configs(wx::wxhtml wx::wxadv wx::wxgl wx::wxcore wx::wxbase RelWithDebInfo Release)

    if(UNIX)
        message(STATUS "wx-config path: ${wxWidgets_CONFIG_EXECUTABLE}")
    endif()

    find_package(JPEG MODULE QUIET)
    find_package(NanoSVG REQUIRED)

    string(REGEX MATCH "wxpng" WX_PNG_BUILTIN ${wxWidgets_LIBRARIES})
    if (PNG_FOUND AND NOT WX_PNG_BUILTIN)
        list(FILTER wxWidgets_LIBRARIES EXCLUDE REGEX png)
        list(APPEND wxWidgets_LIBRARIES ${PNG_LIBRARIES})
    endif ()

    string(REGEX MATCH "wxjpeg" WX_JPEG_BUILTIN ${wxWidgets_LIBRARIES})
    if (JPEG_FOUND AND NOT WX_JPEG_BUILTIN)
        list(FILTER wxWidgets_LIBRARIES EXCLUDE REGEX jpeg)
        list(APPEND wxWidgets_LIBRARIES ${JPEG_LIBRARIES})
    endif ()

    string(REGEX MATCH "wxexpat" WX_EXPAT_BUILTIN ${wxWidgets_LIBRARIES})
    if (EXPAT_FOUND AND NOT WX_EXPAT_BUILTIN)
        list(FILTER wxWidgets_LIBRARIES EXCLUDE REGEX expat)
        list(APPEND wxWidgets_LIBRARIES libexpat)
    endif ()
    
    # This is an issue in the new wxWidgets cmake build, doesn't deal with librt
    find_library(LIBRT rt)
    if(LIBRT)
        list(APPEND wxWidgets_LIBRARIES ${LIBRT})
    endif()

    # This fixes a OpenGL linking issue on OSX. wxWidgets cmake build includes
    # wrong libs for opengl in the link line and it does not link to it by himself.
    # libslic3r_gui will link to opengl anyway, so lets override wx
    list(FILTER wxWidgets_LIBRARIES EXCLUDE REGEX OpenGL)
    
    if (UNIX AND NOT APPLE)
        list(APPEND wxWidgets_LIBRARIES X11 wayland-client wayland-egl EGL)
    endif ()
#    list(REMOVE_ITEM wxWidgets_LIBRARIES oleacc)
    message(STATUS "wx libs: ${wxWidgets_LIBRARIES}")

    add_subdirectory(slic3r)
endif()


# Create a Slic3r executable
# Process mainfests for various platforms.
if (WIN32)
    configure_file(${CMAKE_CURRENT_SOURCE_DIR}/platform/msw/Slic3r.rc.in ${CMAKE_CURRENT_BINARY_DIR}/${SLIC3R_APP_KEY}.rc @ONLY)
    configure_file(${CMAKE_CURRENT_SOURCE_DIR}/platform/msw/gcodeviewer.rc.in ${CMAKE_CURRENT_BINARY_DIR}/${SLIC3R_APP_KEY}-gcodeviewer.rc @ONLY)
    configure_file(${CMAKE_CURRENT_SOURCE_DIR}/platform/msw/PrusaSlicer.manifest.in ${CMAKE_CURRENT_BINARY_DIR}/${SLIC3R_APP_KEY}.manifest @ONLY)
    configure_file(${CMAKE_CURRENT_SOURCE_DIR}/platform/msw/winInstaller.wxs.in ${CMAKE_CURRENT_BINARY_DIR}/winInstaller.wxs @ONLY)
endif ()
if (APPLE)
    configure_file(${CMAKE_CURRENT_SOURCE_DIR}/platform/osx/Info.plist.in ${CMAKE_CURRENT_BINARY_DIR}/Info.plist @ONLY)
endif ()

if (WIN32)
    add_library(Slic3r SHARED PrusaSlicer.cpp PrusaSlicer.hpp)
else ()
    add_executable(Slic3r PrusaSlicer.cpp PrusaSlicer.hpp)
    target_compile_options(Slic3r PRIVATE ${_CC_DEBUG_FLAGS})
endif ()

if (MINGW)
    target_link_options(Slic3r PRIVATE "-Wl,-allow-multiple-definition")
    set_target_properties(Slic3r PROPERTIES PREFIX "")
endif (MINGW)

if (NOT WIN32)
    # Binary name on unix like systems (Linux, Unix)
    set_target_properties(Slic3r PROPERTIES OUTPUT_NAME "${SLIC3R_APP_CMD}")
    # move the exe so it won't collide with a dir (like Slic3r)
    if (CMAKE_CONFIGURATION_TYPES)
        set_target_properties(Slic3r PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/$<CONFIG>/bin")
    else()
        set_target_properties(Slic3r PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
    endif()
    # Omit the build-tree RPATH so build-machine dependency paths are not embedded.
    # Packaging copies the build-tree binary without running install.
    # All dependency-prefix libraries are static, so no runtime path is needed.
    if (SLIC3R_STATIC AND NOT APPLE)
        set_target_properties(Slic3r PROPERTIES SKIP_BUILD_RPATH ON)
    endif ()
endif ()

target_link_libraries(Slic3r PRIVATE libslic3r libcereal)

set(SLIC3R_GENERATED_DEFAULT_ACTIVATED_FILE
    "${CMAKE_CURRENT_BINARY_DIR}/generated-resources/plugins/default_activated.ini")

add_subdirectory(plugins_cpp)
if(NOT (APPLE AND SLIC3R_MACOS_DISTRIBUTION))
    add_subdirectory(plugins_python)
endif()
get_property(_plugin_targets GLOBAL PROPERTY SLIC3R_PLUGIN_PACKAGE_TARGETS)
add_custom_target(plugin_packages)
add_dependencies(plugin_packages ${_plugin_targets})

# Windows exports these same functions from Slic3r.dll through SLIC3R_HOST_API.
if (NOT WIN32)
    find_package(Python3 COMPONENTS Interpreter REQUIRED)
    set(_host_api_root "${CMAKE_CURRENT_SOURCE_DIR}/libslic3r/Api/plugin")
    set(_host_api_generator "${_host_api_root}/python/generate_slic3r_api.py")
    file(GLOB_RECURSE _host_api_headers CONFIGURE_DEPENDS "${_host_api_root}/c/*.h")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${_host_api_generator}" ${_host_api_headers})
    execute_process(COMMAND "${Python3_EXECUTABLE}" -B "${_host_api_generator}" --host-export-names
        COMMAND_ERROR_IS_FATAL ANY
        OUTPUT_VARIABLE _host_api_names OUTPUT_STRIP_TRAILING_WHITESPACE)
    string(REPLACE "\n" ";" _host_api_symbols "${_host_api_names}")

    # Make the executable's C entry points available to plugin packages.
    set(_host_api_link_options)
    if (APPLE)
        set(_host_api_file "${CMAKE_CURRENT_BINARY_DIR}/plugin-host-exports.txt")
        set(_host_api_contents "")
        list(APPEND _host_api_link_options "LINKER:-exported_symbols_list,${_host_api_file}")
        # Mach-O spells C symbols with a leading underscore.
        foreach(_symbol IN LISTS _host_api_symbols)
            string(APPEND _host_api_contents "_${_symbol}\n")
            # Pull the definition from the static library even if the executable does not call it.
            list(APPEND _host_api_link_options "LINKER:-u,_${_symbol}")
        endforeach()
    else ()
        include(CheckLinkerFlag)
        check_linker_flag(CXX "LINKER:--require-defined=main" _host_has_require_defined)
        if (NOT _host_has_require_defined)
            message(FATAL_ERROR "The C plugin host API requires --require-defined; use GNU ld or another linker that supports --require-defined.")
        endif ()
        set(_host_api_file "${CMAKE_CURRENT_BINARY_DIR}/plugin-host-exports.list")
        set(_host_api_contents "{\n")
        # --dynamic-list adds these symbols to the dynamic symbol table without hiding others.
        list(APPEND _host_api_link_options "LINKER:--dynamic-list=${_host_api_file}")
        # Pull definitions from the static library as needed and fail the link if one is missing.
        foreach(_symbol IN LISTS _host_api_symbols)
            string(APPEND _host_api_contents "    ${_symbol};\n")
            list(APPEND _host_api_link_options "LINKER:--require-defined=${_symbol}")
        endforeach()
        string(APPEND _host_api_contents "};\n")
    endif ()
    # Leave an unchanged list untouched so the list alone does not trigger a relink.
    file(CONFIGURE OUTPUT "${_host_api_file}" CONTENT "${_host_api_contents}" @ONLY)
    target_link_options(Slic3r PRIVATE ${_host_api_link_options})
    set_property(TARGET Slic3r APPEND PROPERTY LINK_DEPENDS "${_host_api_file}")
endif ()

# A new data directory copies this file before the plugin loader runs. Build
# its [installed] section from the actual external package list while keeping
# the independently maintained [activated] plugin ids in the template.
get_property(_default_plugin_packages GLOBAL PROPERTY SLIC3R_DEFAULT_PLUGIN_PACKAGES)
list(JOIN _default_plugin_packages "\n" _package_manifest)
file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/generated-resources/plugin-packages-$<CONFIG>.txt"
    CONTENT "${_package_manifest}\n")
set(SLIC3R_DEFAULT_INSTALLED_PLUGIN_ENTRIES "")
foreach(_default_plugin_package IN LISTS _default_plugin_packages)
    string(REPLACE "|" ";" _default_plugin_fields "${_default_plugin_package}")
    list(GET _default_plugin_fields 0 _default_plugin_id)
    list(GET _default_plugin_fields 1 _default_plugin_version)
    list(GET _default_plugin_fields 2 _default_plugin_slicer_version)
    string(APPEND SLIC3R_DEFAULT_INSTALLED_PLUGIN_ENTRIES
        "${_default_plugin_id} = ${_default_plugin_version}\n"
        "${_default_plugin_id}.slicer_version = ${_default_plugin_slicer_version}\n")
endforeach()
get_property(_bundled_exact_plugin_packages GLOBAL PROPERTY SLIC3R_BUNDLED_EXACT_PLUGIN_PACKAGES)
set(SLIC3R_BUNDLED_EXACT_PLUGIN_ENTRIES "")
foreach(_bundled_exact_plugin_package IN LISTS _bundled_exact_plugin_packages)
    string(REPLACE "|" ";" _bundled_exact_fields "${_bundled_exact_plugin_package}")
    list(GET _bundled_exact_fields 0 _bundled_exact_id)
    list(GET _bundled_exact_fields 1 _bundled_exact_version)
    list(GET _bundled_exact_fields 2 _bundled_exact_slicer_version)
    string(APPEND SLIC3R_BUNDLED_EXACT_PLUGIN_ENTRIES
        "${_bundled_exact_id} = ${_bundled_exact_version}\n"
        "${_bundled_exact_id}.slicer_version = ${_bundled_exact_slicer_version}\n")
endforeach()
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/generated-resources/plugins")
configure_file("${CMAKE_CURRENT_SOURCE_DIR}/plugins/default_activated.ini.in"
               "${SLIC3R_GENERATED_DEFAULT_ACTIVATED_FILE}" @ONLY)

if(NOT WIN32)
    set(_version_input "version.inc")
    if(EXISTS "${CMAKE_SOURCE_DIR}/version.date.inc")
        set(_version_input "version.date.inc")
    endif()
    file(SHA256 "${CMAKE_SOURCE_DIR}/${_version_input}" _version_hash)
    file(CONFIGURE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/generated-resources/version-input"
         CONTENT "@_version_input@ @_version_hash@\n" @ONLY)
    string(REPLACE "$<CONFIG>" "\${config}" _image_resources "${SLIC3R_BUILD_RESOURCES_DIR}")
    if(APPLE)
        configure_file(platform/osx/BuildMacOSImage.sh.in BuildMacOSImage.sh @ONLY NEWLINE_STYLE UNIX)
    else()
        configure_file(platform/unix/BuildLinuxImage.sh.in BuildLinuxImage.sh @ONLY NEWLINE_STYLE UNIX)
    endif()
endif()

if (SLIC3R_BUILD_REST_SERVER)
    add_subdirectory(rest_server)
    target_compile_definitions(Slic3r PRIVATE SLIC3R_REST_SERVER_MODE)
    target_link_libraries(Slic3r PRIVATE slic3r_rest slic3r_rest_engine)
endif ()

if (WIN32)
    prusaslicer_copy_dlls(Slic3r)
    # Core slicing requires these runtimes even when REST is disabled.
    install(FILES "$<TARGET_FILE_DIR:Slic3r>/libgmp-10.dll"
        "$<TARGET_FILE_DIR:Slic3r>/libmpfr-4.dll" DESTINATION ".")
endif ()

if (APPLE)
#    add_compile_options(-stdlib=libc++)
#    add_definitions(-DBOOST_THREAD_DONT_USE_CHRONO -DBOOST_NO_CXX11_RVALUE_REFERENCES -DBOOST_THREAD_USES_MOVE)
    # -liconv: boost links to libiconv by default
    target_link_libraries(Slic3r PRIVATE "-liconv -framework IOKit" "-framework CoreFoundation" -lc++)
elseif (MSVC)
    # Manifest is provided through Slic3r.rc, don't generate your own.
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} /MANIFEST:NO")
else ()
    # Boost on Raspberry-Pi does not link to pthreads explicitely.
    target_link_libraries(Slic3r PRIVATE ${CMAKE_DL_LIBS} -lstdc++ Threads::Threads)
endif ()

# Add the Slic3r GUI library, libcurl, OpenGL and GLU libraries.
if (SLIC3R_GUI)
#    target_link_libraries(PrusaSlicer ws2_32 uxtheme setupapi libslic3r_gui ${wxWidgets_LIBRARIES})
target_link_libraries(Slic3r PRIVATE libslic3r_gui)
    if (MSVC)
        target_link_libraries(Slic3r PRIVATE user32.lib Setupapi.lib)
    elseif (MINGW)
        target_link_libraries(Slic3r PRIVATE ws2_32 uxtheme setupapi)
    elseif (APPLE)
        target_link_libraries(Slic3r PRIVATE "-framework OpenGL")
    else ()
        target_link_libraries(Slic3r PRIVATE -ldl)
    endif ()
    if (WIN32)
        find_library(PSAPI_LIB NAMES Psapi)
        if(NOT PSAPI_LIB)
            message("WARNING: Psapi can't be find, trying again with hint to ${CMAKE_WINDOWS_KITS_10_DIR}/Lib/${CMAKE_VS_WINDOWS_TARGET_PLATFORM_VERSION}/um/x64")
            find_library(PSAPI_LIB Psapi PATH "${CMAKE_WINDOWS_KITS_10_DIR}/Lib/${CMAKE_VS_WINDOWS_TARGET_PLATFORM_VERSION}/um/x64")
        endif()
        target_link_libraries(Slic3r PRIVATE ${PSAPI_LIB})
    endif ()
endif ()

# On Windows, a shim application is required to produce a console / non console version of the Slic3r application.
# Also the shim may load the Mesa software OpenGL renderer if the default renderer does not support OpenGL 2.0 and higher.
if (WIN32)
    if (MINGW)
        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -municode")
    endif()
	
    configure_file(${CMAKE_CURRENT_SOURCE_DIR}/libslic3r/libslic3r_version.h.in ${CMAKE_CURRENT_BINARY_DIR}/libslic3r_version.h @ONLY)

    if (SLIC3R_GUI)
        add_executable(Slic3r_app_gui WIN32 PrusaSlicer_app_msvc.cpp ${CMAKE_CURRENT_BINARY_DIR}/${SLIC3R_APP_KEY}.rc)
        target_include_directories(Slic3r_app_gui PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} PUBLIC ${CMAKE_CURRENT_BINARY_DIR})
        target_compile_definitions(Slic3r_app_gui PRIVATE -DSLIC3R_WRAPPER_NOCONSOLE)
        add_dependencies(Slic3r_app_gui Slic3r ${_plugin_targets})
        set_target_properties(Slic3r_app_gui PROPERTIES
            OUTPUT_NAME ${SLIC3R_APP_CMD}
            PDB_NAME "${SLIC3R_APP_CMD}_app_gui"
            ARCHIVE_OUTPUT_NAME "${SLIC3R_APP_CMD}_app_gui")
        target_link_libraries(Slic3r_app_gui PRIVATE boost_headeronly)
    endif ()

    add_executable(Slic3r_app_console PrusaSlicer_app_msvc.cpp ${CMAKE_CURRENT_BINARY_DIR}/${SLIC3R_APP_KEY}.rc)
    target_include_directories(Slic3r_app_console PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} PUBLIC ${CMAKE_CURRENT_BINARY_DIR})
    target_compile_definitions(Slic3r_app_console PRIVATE -DSLIC3R_WRAPPER_CONSOLE)
    add_dependencies(Slic3r_app_console Slic3r ${_plugin_targets})
    set_target_properties(Slic3r_app_console PROPERTIES
        OUTPUT_NAME "${SLIC3R_APP_CMD}_console"
        ARCHIVE_OUTPUT_NAME "${SLIC3R_APP_CMD}_console_app")
    target_link_libraries(Slic3r_app_console PRIVATE boost_headeronly)

    if (SLIC3R_GUI)
        add_executable(PrusaSlicer_app_gcodeviewer WIN32 PrusaSlicer_app_msvc.cpp ${CMAKE_CURRENT_BINARY_DIR}/${SLIC3R_APP_KEY}-gcodeviewer.rc ${CMAKE_CURRENT_BINARY_DIR}/libslic3r_version.h)
        target_include_directories(PrusaSlicer_app_gcodeviewer PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} PUBLIC ${CMAKE_CURRENT_BINARY_DIR})
        target_compile_definitions(PrusaSlicer_app_gcodeviewer PRIVATE -DSLIC3R_WRAPPER_NOCONSOLE -DSLIC3R_WRAPPER_GCODEVIEWER)
        add_dependencies(PrusaSlicer_app_gcodeviewer Slic3r)
        set_target_properties(PrusaSlicer_app_gcodeviewer PROPERTIES
            OUTPUT_NAME "${GCODEVIEWER_APP_CMD}"
            ARCHIVE_OUTPUT_NAME "${GCODEVIEWER_APP_CMD}_app")
        target_link_libraries(PrusaSlicer_app_gcodeviewer PRIVATE boost_headeronly)
    endif ()

    if (SLIC3R_BUILD_REST_SERVER)
        add_executable(Slic3r_app_rest PrusaSlicer_app_msvc.cpp ${CMAKE_CURRENT_BINARY_DIR}/${SLIC3R_APP_KEY}.rc)
        target_include_directories(Slic3r_app_rest PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_BINARY_DIR})
        target_compile_definitions(Slic3r_app_rest PRIVATE SLIC3R_WRAPPER_REST SLIC3R_WRAPPER_CONSOLE)
        target_link_libraries(Slic3r_app_rest PRIVATE boost_headeronly)
        add_dependencies(Slic3r_app_rest Slic3r)
        set_target_properties(Slic3r_app_rest PROPERTIES OUTPUT_NAME "${SLIC3R_APP_CMD}_rest"
            ARCHIVE_OUTPUT_NAME "${SLIC3R_APP_CMD}_rest_app")
    endif ()
endif ()

# Older Windows build trees used a directory junction for resources. A plain
# rmdir removes that junction, but deliberately cannot remove a populated real
# directory created by the new copy-based layout.
if (WIN32)
    if (CMAKE_CONFIGURATION_TYPES)
        foreach (CONF ${CMAKE_CONFIGURATION_TYPES})
            file(TO_NATIVE_PATH "${CMAKE_CURRENT_BINARY_DIR}/${CONF}/resources" WIN_RESOURCES_DIRECTORY)
            if (EXISTS "${WIN_RESOURCES_DIRECTORY}")
                execute_process(
                    COMMAND cmd.exe /C rmdir "${WIN_RESOURCES_DIRECTORY}"
                    OUTPUT_QUIET ERROR_QUIET)
            endif ()
        endforeach ()
    else ()
        file(TO_NATIVE_PATH "${CMAKE_CURRENT_BINARY_DIR}/resources" WIN_RESOURCES_DIRECTORY)
        if (EXISTS "${WIN_RESOURCES_DIRECTORY}")
            execute_process(
                COMMAND cmd.exe /C rmdir "${WIN_RESOURCES_DIRECTORY}"
                OUTPUT_QUIET ERROR_QUIET)
        endif ()
    endif ()
endif ()

# Copy static resources first, then replace the checked-in default plugin file
# with the one generated from the packages enabled by this CMake configuration.
# copy_directory merges into an existing real directory, so plugin archives
# produced by an earlier target build are not discarded when Slic3r relinks.
add_custom_command(TARGET Slic3r POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E copy_directory
        "${SLIC3R_RESOURCES_DIR}" "${SLIC3R_BUILD_RESOURCES_DIR}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory
        "${SLIC3R_BUILD_RESOURCES_DIR}/plugins"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
        "${SLIC3R_GENERATED_DEFAULT_ACTIVATED_FILE}"
        "${SLIC3R_BUILD_RESOURCES_DIR}/plugins/default_activated.ini"
    COMMAND "${CMAKE_COMMAND}" -E remove_directory
        "${SLIC3R_BUILD_RESOURCES_DIR}/plugins/descriptions"
    COMMENT "Copying the resources directory into the build tree"
    VERBATIM)

if (WIN32)
    # This has to be a separate target due to the windows command line lenght limits
    add_custom_target(slic3rDllsCopy ALL DEPENDS Slic3r)
    prusaslicer_copy_dlls(slic3rDllsCopy)

else ()
    if (APPLE AND SLIC3R_GUI)
        # On OSX, the name of the binary matches the name of the Application.
        add_custom_command(TARGET Slic3r POST_BUILD
            COMMAND ls
            # COMMAND ln -sf Slic3r slic3r
            #was: COMMAND ln -sf Slic3r prusa-gcodeviewer
            COMMAND ln -sf ${SLIC3R_APP_CMD} ${GCODEVIEWER_APP_CMD}
            #was: COMMAND ln -sf Slic3r PrusaGCodeViewer
            COMMAND ln -sf ${SLIC3R_APP_CMD} ${GCODEVIEWER_APP_KEY}
            #for tests
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:Slic3r>"
            COMMENT "Symlinking the G-code viewer to Slic3r, symlinking to slic3r and gcodeviewer"
            VERBATIM)
    elseif (SLIC3R_GUI)
        add_custom_command(TARGET Slic3r POST_BUILD
            #was: COMMAND ln -sf Slic3r prusa-gcodeviewer
            COMMAND ln -sf ${SLIC3R_APP_CMD} ${GCODEVIEWER_APP_CMD}
            #for tests
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:Slic3r>"
            COMMENT "Symlinking the G-code viewer to Slic3r"
            VERBATIM)
    endif ()
    if (SLIC3R_BUILD_REST_SERVER)
        add_custom_command(TARGET Slic3r POST_BUILD
            COMMAND ln -sf $<TARGET_FILE_NAME:Slic3r> ${SLIC3R_APP_CMD}-rest
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:Slic3r>"
            COMMENT "Symlinking the REST mode to the application" VERBATIM)
    endif ()
endif ()

# Slic3r binary install target
if (WIN32)
    install(TARGETS Slic3r RUNTIME DESTINATION ".")
    if (SLIC3R_GUI)
        install(TARGETS Slic3r_app_gui RUNTIME DESTINATION ".")
    endif ()
    install(TARGETS Slic3r_app_console RUNTIME DESTINATION ".")
    if (SLIC3R_BUILD_REST_SERVER)
        install(TARGETS Slic3r_app_rest RUNTIME DESTINATION ".")
    endif ()
else ()
    install(TARGETS Slic3r RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")

    # Install the symlink for gcodeviewer
    if (SLIC3R_GUI)
        install(CODE "execute_process(COMMAND ${CMAKE_COMMAND} -E create_symlink ${SLIC3R_APP_CMD} ${GCODEVIEWER_APP_CMD} WORKING_DIRECTORY \$ENV{DESTDIR}/${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_BINDIR})")
    endif ()
    if (SLIC3R_BUILD_REST_SERVER)
        install(CODE "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E create_symlink \"$<TARGET_FILE_NAME:Slic3r>\" \"${SLIC3R_APP_CMD}-rest\" WORKING_DIRECTORY \"\$ENV{DESTDIR}/${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_BINDIR}\")")
    endif ()
endif ()
