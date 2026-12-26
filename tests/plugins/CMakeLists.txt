get_filename_component(_TEST_NAME ${CMAKE_CURRENT_LIST_DIR} NAME)

add_executable(${_TEST_NAME}_tests
    ${_TEST_NAME}_tests.cpp
    ../../src/plugins_cpp/DenseInfill/DenseInfill.cpp
    ../../src/plugins_cpp/ExtraPerimeterOverhangWave/ExtraPerimeterOverhangWave.cpp
    ../../src/plugins_cpp/FlatAreaLayerHeight/FlatAreaLayerHeight.cpp
    ../../src/plugins_cpp/NozzleCleaning/NozzleCleaning.cpp
    ../../src/plugins_cpp/Polyholes/Polyholes.cpp
    ../../src/plugins_cpp/Snapmaker/SnapmakerGCodeExporter.cpp
    ../../src/plugins_cpp/Snapmaker/SnapmakerGCodeFirmware.cpp
    ../../src/plugins_cpp/Snapmaker/SnapmakerGCodeReader.cpp
    ../../src/plugins_cpp/Snapmaker/SnapmakerPlugin.cpp
    clipper_offset_test_helpers.cpp
    gcode_test_helpers.cpp
    perimeter_test_helpers.cpp
    plugin_e2e_test_helpers.cpp
    plugin_test_helpers.cpp
    test_adaptive_cubic_pattern.cpp
    test_lightning_pattern.cpp
    test_auxiliary_layer_helpers.cpp
    test_avoid_crossing_boundary.cpp
    test_avoid_crossing_crossing.cpp
    test_avoid_crossing_e2e.cpp
    test_avoid_crossing_input.cpp
    test_avoid_crossing_router.cpp
    test_avoid_crossing_travel_parity.cpp
    test_bridge_detector_angle.cpp
    test_bridge_detector_cancellation.cpp
    test_bridge_ordering.cpp
    test_bridge_pipeline.cpp
    test_bridge_preparation.cpp
    mesh_queries_c_fixture.c
    plugin_api_headers_c_fixture.c
    support_pattern_c_fixture.c
    mesh_query_visibility_reference.cpp
    test_mesh_queries.cpp
    test_triangle_mesh_storage.cpp
    test_public_kdtree.cpp
    test_clipper_views.cpp
    test_geometry_cleanup_views.cpp
    test_clipper_offset2_parity.cpp
    test_clipper_offset_contacts.cpp
    test_clipper_offset_parity.cpp
    test_clipper_offset_strategies.cpp
    test_bambu_config_export.cpp
    test_config_translations.cpp
    test_deferred_callback_exception.cpp
    test_extrusion_continuity.cpp
    test_extrusion_geometry_units.cpp
    test_extrusion_linear_points.cpp
    test_extrusion_ordered_leaf.cpp
    test_geometry_primitives.cpp
    test_extrusion_split_by_areas.cpp
    test_extrusion_views.cpp
    fan_policy_c_fixture.c
    test_fan_policy.cpp
    test_fan_speedup_timeline.cpp
    test_fff_print_gui_rules.cpp
    test_plugin_activation_config.cpp
    test_plugin_api_compatibility.cpp
    test_plugin_common_clipper.cpp
    test_plugin_common_edge_grid.cpp
    test_plugin_common_work_buffers.cpp
    test_plugin_config.cpp
    test_plugin_e2e_matrix.cpp
    test_plugin_loader_diagnostics.cpp
    test_plugin_package_binary.cpp
    test_plugin_package_name.cpp
    test_plugin_property.cpp
    test_print_records.cpp
    test_printing_entity_property_traversal.cpp
    test_plugin_repository.cpp
    test_plugin_translation_catalogs.cpp
    test_python_gcode_services.cpp
    test_repository_updater.cpp
    test_seam_placer_cost.cpp
    test_seam_placer_fixed_direction.cpp
    test_seam_placer_service.cpp
    test_simple_infill_patterns.cpp
    test_line_pattern.cpp
    test_arachne_infill.cpp
    test_concentric_pattern.cpp
    test_native_extrusion_nesting.cpp
    test_native_extrusion_publication.cpp
    test_native_fill_caches.cpp
    test_native_fill_producers.cpp
    test_native_medial_producers.cpp
    test_native_support_modulation.cpp
    test_native_thin_wall_flow.cpp
    test_smooth_pattern.cpp
    test_post_full_fill_volume.cpp
    test_post_infill_gap_fill.cpp
    test_residual_gap_fill.cpp
    test_rectilinear_connect.cpp
    test_rectilinear_fills.cpp
    test_rectilinear_sawtooth.cpp
    test_rectilinear_with_perimeter.cpp
    test_gcode_default_firmware_session.cpp
    test_gcode_exporter.cpp
    test_step_export.cpp
    test_gcode_statistics.cpp
    test_gcode_custom_gcode_per_print_z.cpp
    test_gcode_feature_gcode.cpp
    test_gcode_firmware_dialects.cpp
    test_arc_geometry.cpp
    test_gcode_firmware_state.cpp
    test_gcode_line_parser.cpp
    test_gcode_layer_height_slider.cpp
    test_gcode_reader_compatibility.cpp
    test_gcode_reader.cpp
    test_snapmaker.cpp
    test_gcode_post_process.cpp
    test_gcode_printing_plan_file_writer.cpp
    test_gcode_script_processor.cpp
    test_gcode_settings_scripts.cpp
    test_gui_rule_explanations.cpp
    test_gui_rule_helpers.cpp
    test_gyroid_pattern.cpp
    test_heater_temperature.cpp
    test_host_preferences.cpp
    test_infill_pattern_init.cpp
    test_infill_pattern_lists.cpp
    test_layer_extrusion_edit_entry_state.cpp
    test_layer_extrusion_edit_fan_speedup.cpp
    test_layer_extrusion_edit_lift.cpp
    test_layer_extrusion_edit_retraction.cpp
    test_layer_extrusion_edit_retraction_wipe.cpp
    test_layer_extrusion_edit_slowdown_solver.cpp
    test_layer_extrusion_edit_small_area_flow.cpp
    test_layer_extrusion_edit_toolchange.cpp
    test_layer_extrusion_edit_toolchange_retract.cpp
    test_layer_extrusion_edit_transition_scope.cpp
    test_layer_extrusion_edit_travel.cpp
    test_layer_extrusion_edit_travel_deceleration.cpp
    test_layer_extrusion_edit_speed.cpp
    test_layer_region_support_flow.cpp
    test_layer_extrusion_edit_temperature.cpp
    test_support_filled_family.cpp
    test_support_grid_family.cpp
    test_support_grid_legacy_compare.cpp
    test_support_interface_gap_fill.cpp
    test_support_tree_dump.cpp
    test_support_tree_routing.cpp
    test_support_tree_settings.cpp
    test_support_tree_volumes.cpp
test_support_tree_family.cpp
    test_support_tree_legacy_compare.cpp
    test_support_publication.cpp
    test_support_slab_placement.cpp
    test_support_contact_cones.cpp
    test_support_contact_xy.cpp
    test_support_volume_constraints.cpp
    test_flat_area_layer_height.cpp
    test_nozzle_cleaning.cpp
    test_ordering_advanced_extrusion_tree.cpp
    test_ordering_engine.cpp
    test_ordering_object_instance_catalog.cpp
    test_ordering_pipeline.cpp
    test_ordering_printing_extrusion_presort.cpp
    test_ordering_wipe_into_first.cpp
    test_ordering_xy_serpentine.cpp
    test_ordering_extrusion_tree.cpp
    test_orchestrator_plugin_execution.cpp
    test_max_overhang_threshold.cpp
    test_overhang_slope_fill.cpp
    test_perimeter_empty_steps.cpp
    test_perimeter_arachne_generator.cpp
    test_perimeter_classic_generator.cpp
    test_perimeter_detect_overhang.cpp
    test_perimeter_extra_perimeter_below_area.cpp
    test_perimeter_extra_perimeter_count.cpp
    test_perimeter_extra_perimeter_odd_layer.cpp
    test_perimeter_extra_perimeters_on_overhangs.cpp
    test_perimeter_fuzzy_skin.cpp
    test_perimeter_loop_direction.cpp
    test_perimeter_hairy_object.cpp
    test_perimeter_mark_first_loop.cpp
    test_perimeter_only_one_perimeter_first_layer.cpp
    test_perimeter_only_one_perimeter_on_top.cpp
    test_perimeter_python_simple_generator.cpp
    test_perimeter_region_groups.cpp
    test_perimeter_remove_gap_fill_on_overhangs.cpp
    test_perimeter_separate_hole_contour.cpp
    test_perimeter_simple_generator.cpp
    test_plugin_storage.cpp
    test_plugin_run_context.cpp
    test_plugin_call_context.cpp
    test_plugin_pipeline_cpp.cpp
    test_plugin_pipeline_interface.cpp
    test_polygon_simplify.cpp
    test_polyholes.cpp
    test_output_filename.cpp
    test_plate_baseline.cpp
    test_printing_plan.cpp
    test_print_plan_islands.cpp
    test_print_status_queue.cpp
    test_retraction_wipe_e2e.cpp
    test_skirt_brim_default_generator.cpp
    test_skirt_brim_pipeline.cpp
    test_elephant_foot_thin_bands.cpp
    test_hole_size_compensation.cpp
    test_slice_volume.cpp
    test_xy_size_compensation_geometry.cpp
    test_xy_size_compensation_integration.cpp
    test_step_pipeline_invalidation.cpp
    test_step_selector_snapshot.cpp
    test_step_selector_traits.cpp
    test_string_helpers.cpp
    test_dense_infill.cpp
    test_support_demand_buildplate_only.cpp
    test_support_demand_modifiers.cpp
    test_support_demand_overhangs.cpp
    test_support_demand_pipeline.cpp
    test_support_toolpath_step.cpp
    test_support_toolpath_legacy.cpp
    test_support_toolpath_branch.cpp
    test_support_branch_classify.cpp
    test_support_common.cpp
    test_support_step.cpp
    test_layer_extrusion_edit_support_acceleration.cpp
    test_support_pattern_service.cpp
    ../libslic3r/test_support_spots_generator.cpp
    test_support_tool_ordering.cpp
    test_temperature_mover.cpp
    test_surface_clean_infill_surfaces.cpp
    test_surface_initial_typed_surface_builder.cpp
    test_surface_infill_region_compatibility_splitter.cpp
    test_surface_solid_shells.cpp
    test_surface_top_surface_expansion.cpp
    test_tool_change_wipe.cpp
    test_travel_zones.cpp
    test_tree_geometry.cpp
    test_vase_multi_island_connector.cpp
    test_vendor_config.cpp
    test_wipe_tower_footprint.cpp
    test_wipe_tower_layout.cpp
    test_wipe_tower_manager.cpp
    test_wipe_tower_toolchange_retract.cpp
    test_wipe_tower_toolchange_unretract.cpp
    test_zone_planner.cpp
    )

foreach(_contract_variant 1 2 failed)
    set(_contract_version ${_contract_variant})
    if(_contract_variant STREQUAL "failed")
        set(_contract_version 2)
    endif()
    string(TOUPPER "${_contract_variant}" _contract_variant_upper)
    add_library(plugin_loader_contract_v${_contract_variant}_fixture SHARED
        plugin_loader_contract_entries.inc
        plugin_loader_fixture.cpp)
    if(_contract_variant STREQUAL "failed")
        target_compile_definitions(plugin_loader_contract_v${_contract_variant}_fixture PRIVATE SLIC3R_TEST_CONTRACT_INIT_FAIL)
    endif()
    target_compile_definitions(plugin_loader_contract_v${_contract_variant}_fixture PRIVATE
        SLIC3R_PLUGIN_EXPORTS SLIC3R_TEST_CONTRACT_VERSION=${_contract_version}
        SLIC3R_TEST_CONTRACT_ID="fixture.contract.v${_contract_variant}")
    target_include_directories(plugin_loader_contract_v${_contract_variant}_fixture PRIVATE ../..)
    if(MSVC)
        target_compile_options(plugin_loader_contract_v${_contract_variant}_fixture PRIVATE /EHs)
    endif()
    if(NOT WIN32)
        target_link_libraries(plugin_loader_contract_v${_contract_variant}_fixture PRIVATE ${CMAKE_DL_LIBS})
    endif()
    set_target_properties(plugin_loader_contract_v${_contract_variant}_fixture PROPERTIES FOLDER "tests/plugins")
    add_dependencies(${_TEST_NAME}_tests plugin_loader_contract_v${_contract_variant}_fixture)
    target_compile_definitions(${_TEST_NAME}_tests PRIVATE
        SLIC3R_TEST_CONTRACT_V${_contract_variant_upper}_DLL=R"\($<TARGET_FILE:plugin_loader_contract_v${_contract_variant}_fixture>\)")
endforeach()

add_library(plugin_loader_missing_register_fixture SHARED plugin_loader_fixture.cpp)
target_compile_definitions(plugin_loader_missing_register_fixture PRIVATE
    SLIC3R_PLUGIN_EXPORTS
    SLIC3R_TEST_PLUGIN_MISSING_REGISTER)
target_include_directories(plugin_loader_missing_register_fixture PRIVATE ../..)
set_target_properties(plugin_loader_missing_register_fixture PROPERTIES FOLDER "tests/plugins")

add_library(plugin_loader_missing_abi_fixture SHARED plugin_loader_fixture.cpp)
target_compile_definitions(plugin_loader_missing_abi_fixture PRIVATE
    SLIC3R_PLUGIN_EXPORTS
    SLIC3R_TEST_PLUGIN_MISSING_ABI)
target_include_directories(plugin_loader_missing_abi_fixture PRIVATE ../..)
set_target_properties(plugin_loader_missing_abi_fixture PROPERTIES FOLDER "tests/plugins")

add_library(plugin_loader_bad_api_major_fixture SHARED plugin_loader_fixture.cpp)
target_compile_definitions(plugin_loader_bad_api_major_fixture PRIVATE
    SLIC3R_PLUGIN_EXPORTS
    SLIC3R_TEST_PLUGIN_BAD_API_MAJOR
    SLIC3R_TEST_PLUGIN_THROW_REGISTER)
target_include_directories(plugin_loader_bad_api_major_fixture PRIVATE ../..)
set_target_properties(plugin_loader_bad_api_major_fixture PROPERTIES FOLDER "tests/plugins")

add_library(plugin_loader_bad_api_minor_fixture SHARED plugin_loader_fixture.cpp)
target_compile_definitions(plugin_loader_bad_api_minor_fixture PRIVATE
    SLIC3R_PLUGIN_EXPORTS
    SLIC3R_TEST_PLUGIN_BAD_API_MINOR)
target_include_directories(plugin_loader_bad_api_minor_fixture PRIVATE ../..)
set_target_properties(plugin_loader_bad_api_minor_fixture PROPERTIES FOLDER "tests/plugins")

add_library(plugin_loader_short_api_table_fixture SHARED plugin_loader_fixture.cpp)
target_compile_definitions(plugin_loader_short_api_table_fixture PRIVATE
    SLIC3R_PLUGIN_EXPORTS
    SLIC3R_TEST_PLUGIN_SHORT_API_TABLE)
target_include_directories(plugin_loader_short_api_table_fixture PRIVATE ../..)
set_target_properties(plugin_loader_short_api_table_fixture PROPERTIES FOLDER "tests/plugins")

add_library(plugin_loader_long_api_table_fixture SHARED plugin_loader_fixture.cpp)
target_compile_definitions(plugin_loader_long_api_table_fixture PRIVATE
    SLIC3R_PLUGIN_EXPORTS
    SLIC3R_TEST_PLUGIN_LONG_API_TABLE)
target_include_directories(plugin_loader_long_api_table_fixture PRIVATE ../..)
set_target_properties(plugin_loader_long_api_table_fixture PROPERTIES FOLDER "tests/plugins")

if (WIN32)
    add_library(plugin_private_dependency SHARED plugin_private_dependency.cpp)
    set_target_properties(plugin_private_dependency PROPERTIES RUNTIME_OUTPUT_DIRECTORY
        "${CMAKE_CURRENT_BINARY_DIR}/private_dependency")
    add_library(plugin_private_consumer SHARED plugin_loader_fixture.cpp)
    target_compile_definitions(plugin_private_consumer PRIVATE SLIC3R_PLUGIN_EXPORTS SLIC3R_TEST_PRIVATE_DEPENDENCY)
    target_include_directories(plugin_private_consumer PRIVATE ../..)
    target_link_libraries(plugin_private_consumer PRIVATE plugin_private_dependency)
    add_dependencies(${_TEST_NAME}_tests plugin_private_consumer)
    target_compile_definitions(${_TEST_NAME}_tests PRIVATE
        SLIC3R_PRIVATE_CONSUMER=R"\($<TARGET_FILE:plugin_private_consumer>\)"
        SLIC3R_PRIVATE_DEPENDENCY=R"\($<TARGET_FILE:plugin_private_dependency>\)")
endif()

add_library(plugin_loader_throw_register_fixture SHARED plugin_loader_fixture.cpp)
target_compile_definitions(plugin_loader_throw_register_fixture PRIVATE
    SLIC3R_PLUGIN_EXPORTS
    SLIC3R_TEST_PLUGIN_THROW_REGISTER)
target_include_directories(plugin_loader_throw_register_fixture PRIVATE ../..)
set_target_properties(plugin_loader_throw_register_fixture PROPERTIES FOLDER "tests/plugins")

add_dependencies(${_TEST_NAME}_tests
    plugin_loader_missing_register_fixture
    plugin_loader_missing_abi_fixture
    plugin_loader_bad_api_major_fixture
    plugin_loader_bad_api_minor_fixture
    plugin_loader_short_api_table_fixture
    plugin_loader_long_api_table_fixture
    plugin_loader_throw_register_fixture)
target_compile_definitions(${_TEST_NAME}_tests PRIVATE
    SLIC3R_FILESYSTEM_TRANSACTION_TESTING
    SLIC3R_TEST_PLUGIN_MISSING_REGISTER_DLL=R"\($<TARGET_FILE:plugin_loader_missing_register_fixture>\)"
    SLIC3R_TEST_PLUGIN_MISSING_ABI_DLL=R"\($<TARGET_FILE:plugin_loader_missing_abi_fixture>\)"
    SLIC3R_TEST_PLUGIN_BAD_API_MAJOR_DLL=R"\($<TARGET_FILE:plugin_loader_bad_api_major_fixture>\)"
    SLIC3R_TEST_PLUGIN_BAD_API_MINOR_DLL=R"\($<TARGET_FILE:plugin_loader_bad_api_minor_fixture>\)"
    SLIC3R_TEST_PLUGIN_SHORT_API_TABLE_DLL=R"\($<TARGET_FILE:plugin_loader_short_api_table_fixture>\)"
    SLIC3R_TEST_PLUGIN_LONG_API_TABLE_DLL=R"\($<TARGET_FILE:plugin_loader_long_api_table_fixture>\)"
    SLIC3R_TEST_PLUGIN_THROW_REGISTER_DLL=R"\($<TARGET_FILE:plugin_loader_throw_register_fixture>\)")

# Malformed protocol fixtures must fail before their throwing registration runs.
foreach(_variant IN ITEMS abi3 abi42 legacy_abi unknown_api zero_api_table missing_vtable invalid_api_size changing_api_size old_speed_fan)
    string(TOUPPER "${_variant}" _variant_upper)
    add_library(plugin_loader_${_variant}_fixture SHARED plugin_loader_fixture.cpp)
    target_compile_definitions(plugin_loader_${_variant}_fixture PRIVATE
        SLIC3R_PLUGIN_EXPORTS
        SLIC3R_TEST_PLUGIN_${_variant_upper}
        SLIC3R_TEST_PLUGIN_THROW_REGISTER)
    target_include_directories(plugin_loader_${_variant}_fixture PRIVATE ../..)
    set_target_properties(plugin_loader_${_variant}_fixture PROPERTIES FOLDER "tests/plugins")
    add_dependencies(${_TEST_NAME}_tests plugin_loader_${_variant}_fixture)
    target_compile_definitions(${_TEST_NAME}_tests PRIVATE
        SLIC3R_TEST_PLUGIN_${_variant_upper}_DLL=R"\($<TARGET_FILE:plugin_loader_${_variant}_fixture>\)")
endforeach()

target_link_libraries(${_TEST_NAME}_tests test_common test_common_data libslic3r)
set_source_files_properties(test_snapmaker.cpp PROPERTIES COMPILE_DEFINITIONS
    "SLIC3R_TEST_DEFAULT_ACTIVATED_INI=R\"(${CMAKE_BINARY_DIR}/src/generated-resources/plugins/default_activated.ini)\"")
if (SLIC3R_PCH AND NOT SLIC3R_SYNTAXONLY)
    # Catch's implementation macros must be set before its first include.
    set_source_files_properties(${_TEST_NAME}_tests.cpp PROPERTIES SKIP_PRECOMPILE_HEADERS ON)
    # Exercise the public KD-tree header without Eigen or other forced includes.
    set_source_files_properties(test_public_kdtree.cpp PROPERTIES SKIP_PRECOMPILE_HEADERS ON)
    target_precompile_headers(${_TEST_NAME}_tests PRIVATE
        "$<$<COMPILE_LANGUAGE:CXX>:${CMAKE_CURRENT_SOURCE_DIR}/plugins_test_pch.hpp>")
endif()
# Scoped to the strict-freeze tests so toggling the option rebuilds only them.
if (SLIC3R_STRICT_FREEZE)
    set_source_files_properties(test_plugin_property.cpp
        PROPERTIES COMPILE_DEFINITIONS SLIC3R_TEST_STRICT_FREEZE=1)
endif()
set_property(TARGET ${_TEST_NAME}_tests PROPERTY FOLDER "tests")
# The C fixtures include the plugin API headers as a C plugin does: compile them as strict C11, without compiler extensions.
set_target_properties(${_TEST_NAME}_tests PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)

if (WIN32)
    target_sources(${_TEST_NAME}_tests PRIVATE plugin_version_metadata.rc)
    prusaslicer_copy_dlls(${_TEST_NAME}_tests)
endif()
set_target_properties(${_TEST_NAME}_tests PROPERTIES ENABLE_EXPORTS ON)

target_compile_definitions(${_TEST_NAME}_tests PRIVATE
    SLIC3R_TEST_BUILD_SLICER_VERSION=R"\(${SLIC3R_VERSION_FULL}\)")

add_executable(plugins_external_tests plugins_external_tests.cpp
    test_external_native_metadata.cpp test_external_polyholes.cpp test_external_snapmaker.cpp)
target_link_libraries(plugins_external_tests test_common libslic3r)
set_target_properties(plugins_external_tests PROPERTIES FOLDER "tests")
target_compile_definitions(plugins_external_tests PRIVATE
    SLIC3R_TEST_EXTERNAL_WORK_DIRECTORY=R"\(${CMAKE_CURRENT_BINARY_DIR}\)")
if (WIN32)
    prusaslicer_copy_dlls(plugins_external_tests)
endif()

# The C++ metadata probe calls the host ABI through PluginBase and PluginPipeline.
add_library(plugin_loader_metadata_fixture SHARED plugin_loader_fixture.cpp)
target_compile_definitions(plugin_loader_metadata_fixture PRIVATE SLIC3R_PLUGIN_EXPORTS SLIC3R_TEST_PLUGIN_METADATA)
target_include_directories(plugin_loader_metadata_fixture PRIVATE ../../src)
if (WIN32)
    target_link_libraries(plugin_loader_metadata_fixture PRIVATE Slic3r)
    target_compile_definitions(plugins_external_tests PRIVATE
        SLIC3R_TEST_PLUGIN_METADATA_HOST_DLL=R"\($<TARGET_FILE:Slic3r>\)")
else()
    target_link_libraries(plugin_loader_metadata_fixture PRIVATE libslic3r)
endif()
set_target_properties(plugin_loader_metadata_fixture PROPERTIES FOLDER "tests/plugins")
add_dependencies(plugins_external_tests plugin_loader_metadata_fixture)
target_compile_definitions(plugins_external_tests PRIVATE
    SLIC3R_TEST_PLUGIN_METADATA_DLL=R"\($<TARGET_FILE:plugin_loader_metadata_fixture>\)")
add_test(NAME plugins_external_native_metadata
    COMMAND plugins_external_tests "[plugins][external][native-metadata]" ${CATCH_EXTRA_ARGS})
set_tests_properties(plugins_external_native_metadata PROPERTIES
    LABELS "plugins;plugins-external"
    TIMEOUT 330
    FAIL_REGULAR_EXPRESSION "No tests ran")

if(MSVC)
    # Link an independent SDK client to the production host, then check its PE import table.
    add_library(gcode_facade_import_fixture SHARED gcode_facade_import_fixture.cpp)
    target_compile_definitions(gcode_facade_import_fixture PRIVATE SLIC3R_PLUGIN_EXPORTS)
    target_include_directories(gcode_facade_import_fixture PRIVATE ../../src)
    target_link_libraries(gcode_facade_import_fixture PRIVATE Slic3r)
    set_target_properties(gcode_facade_import_fixture PROPERTIES FOLDER "tests/plugins")
    add_dependencies(plugins_external_tests gcode_facade_import_fixture)
    add_test(NAME plugins_gcode_facade_c_imports COMMAND "${CMAKE_COMMAND}"
        "-DLINKER=${CMAKE_LINKER}" "-DHOST=$<TARGET_FILE_NAME:Slic3r>"
        "-DPROBE=$<TARGET_FILE:gcode_facade_import_fixture>"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/check_gcode_facade_imports.cmake")
endif()

# Only this test target needs the real package and application.
if (TARGET polyholes_plugin)
    add_dependencies(plugins_external_tests polyholes_plugin_package)
    get_target_property(_polyholes_package_version
        polyholes_plugin SLIC3R_PLUGIN_PACKAGE_VERSION)
    get_target_property(_polyholes_slicer_version
        polyholes_plugin SLIC3R_PLUGIN_SLICER_VERSION)
    target_compile_definitions(plugins_external_tests PRIVATE
        SLIC3R_TEST_POLYHOLES_PLUGIN_DLL=R"\($<TARGET_FILE:polyholes_plugin>\)"
        SLIC3R_TEST_POLYHOLES_PACKAGE_VERSION=R"\(${_polyholes_package_version}\)"
        SLIC3R_TEST_POLYHOLES_SLICER_VERSION=R"\(${_polyholes_slicer_version}\)"
        SLIC3R_TEST_BUILD_SLICER_VERSION=R"\(${SLIC3R_VERSION_FULL}\)"
    )
endif()

if (TARGET snapmaker_plugin)
    add_dependencies(plugins_external_tests snapmaker_plugin_package)
    get_target_property(_snapmaker_archive snapmaker_plugin SLIC3R_PLUGIN_ARCHIVE)
    get_target_property(_snapmaker_package_version snapmaker_plugin SLIC3R_PLUGIN_PACKAGE_VERSION)
    get_target_property(_snapmaker_slicer_version snapmaker_plugin SLIC3R_PLUGIN_SLICER_VERSION)
    target_compile_definitions(plugins_external_tests PRIVATE
        SLIC3R_TEST_SNAPMAKER_PLUGIN_DLL=R"\($<TARGET_FILE:snapmaker_plugin>\)"
        SLIC3R_TEST_SNAPMAKER_PACKAGE_VERSION=R"\(${_snapmaker_package_version}\)"
        SLIC3R_TEST_SNAPMAKER_SLICER_VERSION=R"\(${_snapmaker_slicer_version}\)"
        SLIC3R_TEST_SNAPMAKER_ARCHIVE=R"\(${_snapmaker_archive}\)")
    add_test(NAME plugins_external_snapmaker_repository
        COMMAND plugins_external_tests "[plugins][external][repository][snapmaker]" ${CATCH_EXTRA_ARGS})
    set_tests_properties(plugins_external_snapmaker_repository PROPERTIES
        LABELS "plugins;plugins-external" TIMEOUT 120 FAIL_REGULAR_EXPRESSION "No tests ran")
    if (WIN32 AND TARGET Slic3r_app_console)
        add_dependencies(plugins_external_tests Slic3r_app_console)
        if (TARGET slic3rDllsCopy)
            add_dependencies(plugins_external_tests slic3rDllsCopy)
        endif()
        target_compile_definitions(plugins_external_tests PRIVATE
            SLIC3R_TEST_EXTERNAL_SNAPMAKER_CLI=1
            SLIC3R_TEST_SNAPMAKER_DEFAULT_ACTIVATED_INI=R"\(${CMAKE_BINARY_DIR}/src/generated-resources/plugins/default_activated.ini\)"
            SLIC3R_TEST_SNAPMAKER_CLI_EXECUTABLE=R"\($<TARGET_FILE:Slic3r_app_console>\)")
        add_test(NAME plugins_external_snapmaker_cli
            COMMAND plugins_external_tests "[plugins][external][snapmaker][cli]" ${CATCH_EXTRA_ARGS})
        set_tests_properties(plugins_external_snapmaker_cli PROPERTIES
            LABELS "plugins;plugins-external" TIMEOUT 120 FAIL_REGULAR_EXPRESSION "No tests ran")
    endif()
endif()

set(_plugins_external_cli_available FALSE)
if (WIN32 AND TARGET polyholes_plugin AND TARGET Slic3r_app_console
    AND TARGET python_plugin_loader AND TARGET python_polyholes_package)
    set(_plugins_external_cli_available TRUE)
    add_dependencies(plugins_external_tests Slic3r_app_console python_plugin_loader python_polyholes_package)
    if (TARGET slic3rDllsCopy)
        add_dependencies(plugins_external_tests slic3rDllsCopy)
    endif()
    target_compile_definitions(plugins_external_tests PRIVATE
        SLIC3R_TEST_EXTERNAL_POLYHOLES_CLI=1
        SLIC3R_TEST_CLI_EXECUTABLE=R"\($<TARGET_FILE:Slic3r_app_console>\)"
        SLIC3R_TEST_DEFAULT_ACTIVATED_INI=R"\(${CMAKE_BINARY_DIR}/src/generated-resources/plugins/default_activated.ini\)")
else()
    message(STATUS "plugins_external_tests CLI comparison disabled: requires Windows with polyholes_plugin, Slic3r_app_console, python_plugin_loader, and python_polyholes_package.")
endif()

add_test(NAME plugins_external_metadata
    COMMAND plugins_external_tests "[plugins][external][repository]~[snapmaker]" ${CATCH_EXTRA_ARGS})
set_tests_properties(plugins_external_metadata PROPERTIES
    LABELS "plugins;plugins-external"
    TIMEOUT 120
    FAIL_REGULAR_EXPRESSION "No tests ran")
if (NOT TARGET polyholes_plugin)
    set_tests_properties(plugins_external_metadata PROPERTIES DISABLED TRUE)
endif()

add_test(NAME plugins_external_tests
    COMMAND plugins_external_tests "[plugins][external][polyholes][cli]" ${CATCH_EXTRA_ARGS})
set_tests_properties(plugins_external_tests PROPERTIES
    LABELS "plugins;plugins-external"
    TIMEOUT 300
    FAIL_REGULAR_EXPRESSION "No tests ran")
if (NOT _plugins_external_cli_available)
    set_tests_properties(plugins_external_tests PROPERTIES DISABLED TRUE)
endif()

if (TARGET flat_area_layer_height_plugin)
    get_target_property(_flat_area_package_version
        flat_area_layer_height_plugin SLIC3R_PLUGIN_PACKAGE_VERSION)
    get_target_property(_flat_area_slicer_version
        flat_area_layer_height_plugin SLIC3R_PLUGIN_SLICER_VERSION)
    target_compile_definitions(${_TEST_NAME}_tests PRIVATE
        SLIC3R_TEST_FLAT_AREA_PACKAGE_VERSION=R"\(${_flat_area_package_version}\)"
        SLIC3R_TEST_FLAT_AREA_SLICER_VERSION=R"\(${_flat_area_slicer_version}\)"
    )
endif()

if (TARGET python_plugin_loader)
    set(_python_plugin_package_targets
        python_example_noop_package
        python_hairy_object_package
        python_initial_typed_surface_builder_package
        python_polyholes_high_level_package
        python_polyholes_package
        python_simple_perimeter_generator_package
    )
    target_compile_definitions(${_TEST_NAME}_tests PRIVATE SLIC3R_TEST_PYTHON_PLUGINS)
    get_target_property(_bridge_archive python_plugin_loader SLIC3R_PLUGIN_ARCHIVE)
    target_compile_definitions(${_TEST_NAME}_tests PRIVATE
        SLIC3R_TEST_BRIDGE_ARCHIVE=R"\(${_bridge_archive}\)"
        SLIC3R_TEST_BRIDGE_API=R"\(${CMAKE_SOURCE_DIR}/src/libslic3r/Api/plugin/python/slic3r_api.py\)")

    # The production loader discovers pure Python packages as siblings of its
    # own package. Recreate that installed layout around the test executable so
    # tests exercise the same path instead of relying on scripts embedded in
    # the bridge package.
    # Match the test executable's default output directory without referring to
    # the test target, which would make it depend on this runtime target.
    get_property(_python_test_multi_config GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
    if (_python_test_multi_config)
        set(_python_test_runtime_directory "${CMAKE_CURRENT_BINARY_DIR}/$<CONFIG>")
    else ()
        set(_python_test_runtime_directory "${CMAKE_CURRENT_BINARY_DIR}")
    endif ()
    set(_python_plugin_package_ids
        python.example.noop
        python.perimeter.post_process.hairy_object
        python.surface.initial_typed_surface_builder
        python.polyholes.high_level
        python.polyholes
        python.perimeter.generator.simple
    )
    set(_python_plugin_copy_commands)
    list(LENGTH _python_plugin_package_targets _python_plugin_package_count)
    math(EXPR _python_plugin_package_last "${_python_plugin_package_count} - 1")
    foreach(_python_plugin_package_idx RANGE ${_python_plugin_package_last})
        list(GET _python_plugin_package_targets ${_python_plugin_package_idx} _python_plugin_package_target)
        list(GET _python_plugin_package_ids ${_python_plugin_package_idx} _python_plugin_package_id)
        get_target_property(_python_plugin_package_directory
            ${_python_plugin_package_target} SLIC3R_PLUGIN_PACKAGE_DIRECTORY)
        list(APPEND _python_plugin_copy_commands
            COMMAND "${CMAKE_COMMAND}" -E remove_directory
                "${_python_test_runtime_directory}/plugins/${_python_plugin_package_id}"
            COMMAND "${CMAKE_COMMAND}" -E copy_directory
                "${_python_plugin_package_directory}"
                "${_python_test_runtime_directory}/plugins/${_python_plugin_package_id}"
        )
    endforeach()

    # The neutral Python packages follow the public plugin table version.
    set(_plugin_types_header "${CMAKE_SOURCE_DIR}/src/libslic3r/Api/plugin/c/slic3r_plugin_types.h")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_plugin_types_header}")
    file(STRINGS "${_plugin_types_header}" _plugin_types_major REGEX "^#define SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR ")
    file(STRINGS "${_plugin_types_header}" _plugin_types_minor REGEX "^#define SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR ")
    string(REGEX REPLACE "^.* ([0-9]+)u$" "\\1" _plugin_types_major "${_plugin_types_major}")
    string(REGEX REPLACE "^.* ([0-9]+)u$" "\\1" _plugin_types_minor "${_plugin_types_minor}")
    set(TEST_PLUGIN_TYPES_VERSION "${_plugin_types_major}.${_plugin_types_minor}")
    foreach(_package hidden_python_package pure_python_package python_priority_low_package python_priority_high_package)
        configure_file("${_package}/version.ini.in" "${_package}/version.ini" @ONLY)
    endforeach()

    set(_python_payload_fixture_commands)
    foreach(_variant declared missing)
        set(fixture_id "python.test.perimeter_payload.${_variant}")
        set(payload_requirement "")
        if(_variant STREQUAL "declared")
            set(payload_requirement "steps/slic3r_step_perimeter.h = 2.0")
        endif()
        foreach(_file description.ini version.ini plugin.py)
            configure_file("python_perimeter_payload_package/${_file}.in" "${fixture_id}/${_file}" @ONLY)
        endforeach()
        list(APPEND _python_payload_fixture_commands
            COMMAND "${CMAKE_COMMAND}" -E copy_directory
                "${CMAKE_CURRENT_BINARY_DIR}/${fixture_id}"
                "${_python_test_runtime_directory}/plugins/${fixture_id}")
    endforeach()

    set(_python_service_admission_commands)
    foreach(_variant declared missing)
        set(fixture_id "python.test.service_admission.${_variant}")
        set(service_requirements "")
        set(thumbnail_mask 2)
        if(_variant STREQUAL "declared")
            set(thumbnail_mask 1)
            set(service_requirements [=[
steps/slic3r_step_seam_placer.h = 4.0
slic3r_bridge_detector.h = 2.0
steps/slic3r_step_bridge_detector.h = 2.0
slic3r_gcode_firmware.h = 7.0
steps/slic3r_step_gcode_firmware.h = 7.0
slic3r_gcode_reader.h = 3.0
steps/slic3r_step_gcode_reader.h = 4.0
slic3r_gcode_thumbnail.h = 3.0
steps/slic3r_step_gcode_thumbnail.h = 2.0
steps/slic3r_step_wipe_tower_wipe.h = 3.0
]=])
        endif()
        foreach(_file description.ini version.ini plugin.py)
            configure_file("python_service_admission_package/${_file}.in" "${fixture_id}/${_file}" @ONLY)
        endforeach()
        list(APPEND _python_service_admission_commands
            COMMAND "${CMAKE_COMMAND}" -E copy_directory
                "${CMAKE_CURRENT_BINARY_DIR}/${fixture_id}"
                "${_python_test_runtime_directory}/plugins/${fixture_id}")
    endforeach()

    add_custom_target(${_TEST_NAME}_python_runtime
        COMMAND "${CMAKE_COMMAND}" -E remove_directory
            "${_python_test_runtime_directory}/plugins/python"
        COMMAND "${CMAKE_COMMAND}" -E make_directory
            "${_python_test_runtime_directory}/plugins/python"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "$<TARGET_FILE:python_plugin_loader>"
            "${_python_test_runtime_directory}/plugins/python/$<TARGET_FILE_NAME:python_plugin_loader>"
        COMMAND "${CMAKE_COMMAND}" -E remove_directory
            "${_python_test_runtime_directory}/plugins/python/python"
        COMMAND "${CMAKE_COMMAND}" -E copy_directory
            "$<TARGET_FILE_DIR:python_plugin_loader>/python"
            "${_python_test_runtime_directory}/plugins/python/python"
        COMMAND "${CMAKE_COMMAND}" -E remove_directory
            "${_python_test_runtime_directory}/plugins/python.external.package_root"
        COMMAND "${CMAKE_COMMAND}" -E copy_directory
            "${CMAKE_CURRENT_SOURCE_DIR}/pure_python_package"
            "${_python_test_runtime_directory}/plugins/python.external.package_root"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${CMAKE_CURRENT_BINARY_DIR}/pure_python_package/version.ini"
            "${_python_test_runtime_directory}/plugins/python.external.package_root/version.ini"
        COMMAND "${CMAKE_COMMAND}" -E remove_directory
            "${_python_test_runtime_directory}/plugins/.python.hidden.transaction"
        COMMAND "${CMAKE_COMMAND}" -E copy_directory
            "${CMAKE_CURRENT_SOURCE_DIR}/hidden_python_package"
            "${_python_test_runtime_directory}/plugins/.python.hidden.transaction"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${CMAKE_CURRENT_BINARY_DIR}/hidden_python_package/version.ini"
            "${_python_test_runtime_directory}/plugins/.python.hidden.transaction/version.ini"
        ${_python_plugin_copy_commands}
        ${_python_payload_fixture_commands}
        ${_python_service_admission_commands}
        COMMAND "${CMAKE_COMMAND}" -E remove_directory
            "${_python_test_runtime_directory}/plugins/python.test.priority.low"
        COMMAND "${CMAKE_COMMAND}" -E copy_directory
            "${CMAKE_CURRENT_SOURCE_DIR}/python_priority_low_package"
            "${_python_test_runtime_directory}/plugins/python.test.priority.low"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${CMAKE_CURRENT_BINARY_DIR}/python_priority_low_package/version.ini"
            "${_python_test_runtime_directory}/plugins/python.test.priority.low/version.ini"
        COMMAND "${CMAKE_COMMAND}" -E remove_directory
            "${_python_test_runtime_directory}/plugins/python.test.priority.high"
        COMMAND "${CMAKE_COMMAND}" -E copy_directory
            "${CMAKE_CURRENT_SOURCE_DIR}/python_priority_high_package"
            "${_python_test_runtime_directory}/plugins/python.test.priority.high"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${CMAKE_CURRENT_BINARY_DIR}/python_priority_high_package/version.ini"
            "${_python_test_runtime_directory}/plugins/python.test.priority.high/version.ini"
        COMMENT "Copy Python plugin runtime to plugin tests"
        VERBATIM
    )
    add_dependencies(${_TEST_NAME}_python_runtime python_plugin_loader_package ${_python_plugin_package_targets})
    add_dependencies(${_TEST_NAME}_tests ${_TEST_NAME}_python_runtime)

    # The test executable exports the host ABI itself. Remove the application
    # DLL after the normal runtime-copy commands so the Python bridge resolves
    # registration functions from the test process.
    add_custom_command(TARGET ${_TEST_NAME}_tests POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E rm -f
            "$<TARGET_FILE_DIR:${_TEST_NAME}_tests>/Slic3r.dll"
        VERBATIM
    )
endif()

add_test(${_TEST_NAME}_tests ${_TEST_NAME}_tests "[plugins]" ${CATCH_EXTRA_ARGS})
add_test(NAME plugins_inactive_firmware
    COMMAND $<TARGET_FILE:${_TEST_NAME}_tests> "[.inactive-firmware]" ${CATCH_EXTRA_ARGS})
set_tests_properties(plugins_inactive_firmware PROPERTIES
    ENVIRONMENT "SLIC3R_TEST_WITHOUT_FIRMWARE=1")

add_test(NAME plugins_inactive_loop_direction
    COMMAND $<TARGET_FILE:${_TEST_NAME}_tests> "[.inactive-loop-direction]" ${CATCH_EXTRA_ARGS})
set_tests_properties(plugins_inactive_loop_direction PROPERTIES
    ENVIRONMENT "SLIC3R_TEST_WITHOUT_LOOP_DIRECTION=1")

add_test(NAME plugins_inactive_builder_import
    COMMAND $<TARGET_FILE:${_TEST_NAME}_tests> "[.inactive-builder-import]" ${CATCH_EXTRA_ARGS})
set_tests_properties(plugins_inactive_builder_import PROPERTIES
    ENVIRONMENT "SLIC3R_TEST_WITHOUT_BY_OBJECT=1")
add_test(NAME plugins_inactive_builder_settings
    COMMAND $<TARGET_FILE:${_TEST_NAME}_tests> "[.inactive-builder-settings]" ${CATCH_EXTRA_ARGS})
set_tests_properties(plugins_inactive_builder_settings PROPERTIES
    ENVIRONMENT "SLIC3R_TEST_WITHOUT_BY_OBJECT=1")

find_package(Python3 REQUIRED COMPONENTS Interpreter)
if(WIN32 AND TARGET python_plugin_loader)
    set(_assembler_bridge "${_bridge_archive}")
endif()
add_test(NAME plugins_image
    COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/test_plugin_image.py")
set_tests_properties(plugins_image PROPERTIES TIMEOUT 60 LABELS "plugins")
add_test(NAME plugins_assembler
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test_plugin_assembler.py"
        "$<TARGET_FILE:${_TEST_NAME}_tests>" ${_assembler_bridge})
set_tests_properties(plugins_assembler PROPERTIES TIMEOUT 60 LABELS "plugins")
add_test(NAME plugins_contract_generator
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test_plugin_contract_generator.py")
set_tests_properties(plugins_contract_generator PROPERTIES TIMEOUT 60 LABELS "plugins;contracts")
# Hidden probes intentionally stop their process, so a separate driver checks
# the guard's status and diagnostic without aborting the ordinary plugin suite.
add_test(NAME plugins_seam_visibility_guard
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test_seam_visibility_guard.py"
        "$<TARGET_FILE:${_TEST_NAME}_tests>")
set_tests_properties(plugins_seam_visibility_guard PROPERTIES TIMEOUT 180 LABELS "plugins;seam-visibility")

# The measured parent must not share its timing destination with isolated registries.
add_test(NAME plugins_exporter_child_timings
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test_plugins_test_timings.py"
        "$<TARGET_FILE:${_TEST_NAME}_tests>" ExporterChildTimingTests)
set_tests_properties(plugins_exporter_child_timings PROPERTIES TIMEOUT 780 LABELS "plugins;exporter;timings")

# Keep the residual pass and its volume composition available as a focused gate.
add_test(NAME infill_gap_fill COMMAND ${_TEST_NAME}_tests "[plugins][infill][gap-fill]")
set_tests_properties(infill_gap_fill PROPERTIES LABELS "infill;gap-fill" TIMEOUT 180)
add_test(NAME support_interface_gap_fill COMMAND ${_TEST_NAME}_tests "[support-gap-fill]")
set_tests_properties(support_interface_gap_fill PROPERTIES LABELS "support;gap-fill" TIMEOUT 900)

# Retraction filtering has its own gate, independent of unrelated plan fixtures.
add_test(NAME retraction_crossing_policy COMMAND ${_TEST_NAME}_tests "[plugins][layer-extrusion-edit][retraction][crossing-policy]")
set_tests_properties(retraction_crossing_policy PROPERTIES LABELS "retraction" TIMEOUT 180)

# The export gate uses the production registry and the host's default plugins.
if(TARGET Slic3r_app_console)
    find_package(Python3 QUIET COMPONENTS Interpreter)
    if(Python3_Interpreter_FOUND)
        add_test(NAME infill_gap_fill_export
            COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test_post_infill_gap_fill_export.py"
                --host "$<TARGET_FILE:Slic3r_app_console>"
                --defaults "${CMAKE_BINARY_DIR}/src/generated-resources/plugins/default_activated.ini"
                --runtime-path "$<TARGET_FILE_DIR:${_TEST_NAME}_tests>"
                --output "${CMAKE_BINARY_DIR}/temp/infill-gap-fill-export")
        set_tests_properties(infill_gap_fill_export PROPERTIES LABELS "infill;gap-fill;plugin-e2e" TIMEOUT 300)
        add_test(NAME retraction_crossing_export
            COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test_retraction_crossing_export.py"
                --host "$<TARGET_FILE:Slic3r_app_console>"
                --defaults "${CMAKE_BINARY_DIR}/src/generated-resources/plugins/default_activated.ini"
                --runtime-path "$<TARGET_FILE_DIR:${_TEST_NAME}_tests>"
                --output "${CMAKE_BINARY_DIR}/temp/f21/retraction-exports")
        set_tests_properties(retraction_crossing_export PROPERTIES LABELS "retraction;plugin-e2e" TIMEOUT 900)
    endif()
endif()
