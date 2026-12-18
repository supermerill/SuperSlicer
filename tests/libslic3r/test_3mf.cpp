///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include <catch2/catch.hpp>

#include <cmath>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <boost/filesystem/operations.hpp>

#include "preset_test_helpers.hpp"
#include "libslic3r/EmbossShape.hpp"
#include "libslic3r/Format/3mf.hpp"
#include "libslic3r/Format/STL.hpp"
#include "libslic3r/miniz_extension.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/TriangleMesh.hpp"

/*
These tests check 3MF geometry, file paths, saved layer-height profiles and the SVG
sources of emboss shapes. They also check fan speeds, overhang speeds and accelerations
in the settings written for PrusaSlicer. This test executable initializes plugin
definitions at startup.
The layer-height profile, settings and SVG tests write files under
PresetTest::TemporaryDirectory. It removes the directory on destruction and ignores
cleanup errors.

Geometry/path cases: load existing projects or compare geometry after saving
Layer-height cases
Shared SVG case: three parts share a source whose bytes are missing from the
first part, and another part uses a different source.
The archive holds one entry per source, and the reader uses the first entry
when a path is repeated.
Disk-only SVG case: a part whose source bytes are not in memory still exports.
Its SVG reference survives a reload, but the archive does not contain the source.
Emboss-shape parser case: pass XML attributes in memory to check that an SVG
reference is kept only when an archive path is present.

Operation notes:
- store_3mf: save a two-point or three-point profile
- load_3mf: restore it from the archive
- Compare its values within the exporter's decimal precision

Representative direct calls (branches are not a timeline):

    SCENARIO()
        |-- load_stl()
        |-- src_model.add_default_instances()
        |-- src_model.objects()
        |-- src_volume_transform.set_offset()
        |-- src_volume_transform.set_rotation()
        `-- load_3mf()

    Fan speed, overhang speed and acceleration tests
    `-- export_prusa_settings(): return the converted settings
        |-- store_3mf(): save a cube with the supplied settings to a temporary 3MF
        |-- ZipReader: open the archive
        |-- mz_zip_reader_locate_file(): find Metadata/Slic3r_PE.config
        |-- mz_zip_reader_file_stat(): get its uncompressed size
        `-- mz_zip_reader_extract_to_mem(): read its text

    TEST_CASE("3MF stores a shared emboss SVG source once and reloads repeated entries")
        |-- store_3mf(): save parts with shared and distinct sources
        |-- count_archive_entries(): check how many entries each source has
        |-- copy_archive_repeating_entry(): insert a different SVG at the shared path
        `-- load_3mf(): check which source each part receives

    TEST_CASE("3MF omits an emboss SVG source that is only on disk")
        |-- store_3mf(): save the part without its SVG bytes
        |-- count_archive_entries(): check that the SVG was not embedded
        `-- load_3mf(): check that the reference survives without SVG bytes

    TEST_CASE("3MF shape parser drops an SVG reference without an archive path")
        `-- read_emboss_shape(): check which attributes keep the SVG reference
*/

namespace Slic3r {
// Parse one emboss-shape XML element from alternating name/value strings
// (num_attributes is the array length); defined in 3mf.cpp.
std::optional<EmbossShape> read_emboss_shape(const char **attributes, unsigned int num_attributes);
}

using namespace Slic3r;

namespace {
// Save a cube with config to a temporary 3MF file and return the raw text of
// Metadata/Slic3r_PE.config. Fails the test if saving or reading fails.
std::string export_prusa_settings(const DynamicPrintConfig &config);
// Return how many entries of the ZIP archive at path have the given name.
size_t count_archive_entries(const std::string &path, const std::string &name);
// Copy the archive to target and insert a different SVG immediately after the named entry.
void copy_archive_repeating_entry(const std::string &source, const std::string &target, const std::string &name);
}

SCENARIO("Reading 3mf file", "[3mf]") {
    GIVEN("umlauts in the path of the file") {
        Model model;
        WHEN("3mf model is read") {
        	std::string path = std::string(TEST_DATA_DIR) + "/test_3mf/Geräte/Büchse.3mf";
        	DynamicPrintConfig config;
            ConfigSubstitutionContext ctxt{ ForwardCompatibilitySubstitutionRule::Disable };
            bool ret = load_3mf(path.c_str(), config, ctxt, &model, false, false);
            THEN("load should succeed") {
                REQUIRE(ret);
            }
        }
    }
}

SCENARIO("Export+Import geometry to/from 3mf file cycle", "[3mf]") {
    GIVEN("world vertices coordinates before save") {
        // load a model from stl file
        Model src_model;
        std::string src_file = std::string(TEST_DATA_DIR) + "/test_3mf/Prusa.stl";
        load_stl(src_file.c_str(), &src_model);
        src_model.add_default_instances();

        ModelObject* src_object = &src_model.objects().front();

        // apply generic transformation to the 1st volume
        Geometry::Transformation src_volume_transform;
        src_volume_transform.set_offset({ 10.0, 20.0, 0.0 });
        src_volume_transform.set_rotation({ Geometry::deg2rad(25.0), Geometry::deg2rad(35.0), Geometry::deg2rad(45.0) });
        src_volume_transform.set_scaling_factor({ 1.1, 1.2, 1.3 });
        src_volume_transform.set_mirror({ -1.0, 1.0, -1.0 });
        src_object->volumes.front()->set_transformation(src_volume_transform);

        // apply generic transformation to the 1st instance
        Geometry::Transformation src_instance_transform;
        src_instance_transform.set_offset({ 5.0, 10.0, 0.0 });
        src_instance_transform.set_rotation({ Geometry::deg2rad(12.0), Geometry::deg2rad(13.0), Geometry::deg2rad(14.0) });
        src_instance_transform.set_scaling_factor({ 0.9, 0.8, 0.7 });
        src_instance_transform.set_mirror({ 1.0, -1.0, -1.0 });
        src_object->instances.front()->set_transformation(src_instance_transform);

        WHEN("model is saved+loaded to/from 3mf file") {
            // save the model to 3mf file
            std::string test_file = std::string(TEST_DATA_DIR) + "/test_3mf/prusa.3mf";
            store_3mf(test_file.c_str(), &src_model, nullptr, OptionStore3mf{}.set_fullpath_sources(false));

            // load back the model from the 3mf file
            Model dst_model;
            DynamicPrintConfig dst_config;
            {
                ConfigSubstitutionContext ctxt{ ForwardCompatibilitySubstitutionRule::Disable };
                load_3mf(test_file.c_str(), dst_config, ctxt, &dst_model, false, false);
            }
            boost::filesystem::remove(test_file);

            // compare meshes
            TriangleMesh src_mesh = src_model.mesh();
            TriangleMesh dst_mesh = dst_model.mesh();

            bool res = src_mesh.its.vertices.size() == dst_mesh.its.vertices.size();
            if (res) {
                for (size_t i = 0; i < dst_mesh.its.vertices.size(); ++i) {
                    res &= dst_mesh.its.vertices[i].isApprox(src_mesh.its.vertices[i]);
                }
            }
            THEN("world vertices coordinates after load match") {
                REQUIRE(res);
            }
        }
    }
}

SCENARIO("2D convex hull of sinking object", "[3mf]") {
    GIVEN("model") {
        // load a model
        Model model;
        std::string src_file = std::string(TEST_DATA_DIR) + "/test_3mf/Prusa.stl";
        load_stl(src_file.c_str(), &model);
        model.add_default_instances();

        WHEN("model is rotated, scaled and set as sinking") {
            ModelObject* object = &model.objects().front();
            object->center_around_origin(false);

            // set instance's attitude so that it is rotated, scaled and sinking
            ModelInstance* instance = object->instances.front();
            instance->set_rotation(X, -M_PI / 4.0);
            instance->set_offset(Vec3d::Zero());
            instance->set_scaling_factor({ 2.0, 2.0, 2.0 });

            // calculate 2D convex hull
            Polygon hull_2d = object->convex_hull_2d(instance->get_transformation().get_matrix());

            // verify result
            Points result = {
                { -91501496, -15914144 },
                { 91501496, -15914144 },
                { 91501496, 4243 },
                { 78229680, 4246883 },
                { 56898100, 4246883 },
                { -85501496, 4242641 },
                { -91501496, 4243 }
            };

            // Allow 1um error due to floating point rounding.
            const coord_t tolerance = scale_i(0.001);
            bool res = hull_2d.points.size() == result.size();
            if (res)
                for (size_t i = 0; i < result.size(); ++ i) {
                    const Point &p1 = result[i];
                    const Point &p2 = hull_2d.points[i];
                    if (std::abs(p1.x() - p2.x()) > tolerance || std::abs(p1.y() - p2.y()) > tolerance) {
                        res = false;
                        break;
                    }
                }

            THEN("2D convex hull should match with reference") {
                REQUIRE(res);
            }
        }
    }
}

// Reload two-point and three-point profiles. Allow the exporter's decimal rounding when comparing values.
TEST_CASE("3MF round-trip keeps layer height profiles", "[3mf][layer-height-profile]")
{
    const std::vector<std::vector<double>> profiles = {
        {0.0, 0.2, 20.0, 0.1},
        {0.0, 0.2, 10.0, 0.1, 20.0, 0.3}
    };
    PresetTest::TemporaryDirectory directory;
    const std::string path = (directory.path() / "layer_height_profile.3mf").u8string();
    for (const std::vector<double> &expected : profiles) {
        CAPTURE(expected.size());
        Model model;
        ModelObject *object = model.add_object("cube", "cube.stl", make_cube(20, 20, 20));
        object->add_instance();
        object->layer_height_profile.set(expected);
        REQUIRE(store_3mf(path.c_str(), &model, nullptr));

        Model loaded;
        DynamicPrintConfig config;
        ConfigSubstitutionContext substitutions{ForwardCompatibilitySubstitutionRule::Disable};
        REQUIRE(load_3mf(path.c_str(), config, substitutions, &loaded, false, false));
        REQUIRE(loaded.objects().size() == 1);
        const std::vector<double> &actual = loaded.objects().front().layer_height_profile.get();
        REQUIRE(actual.size() == expected.size());
        for (size_t i = 0; i < expected.size(); ++i)
            CHECK(std::abs(actual[i] - expected[i]) <= 1e-6);
    }
}

// The printer minimum sets a floor for the default fan speed and replaces a disabled bridge speed.
TEST_CASE("3MF exports PrusaSlicer fan speeds with or without a printer minimum", "[3mf]")
{
    DynamicPrintConfig config;
    config.set_key_value("default_fan_speed", new ConfigOptionInts{15});
    config.option("bridge_fan_speed", true)->set_enabled(false);
    std::string expected_default;
    std::string expected_bridge;
    SECTION("No firmware minimum") {
        REQUIRE_FALSE(config.has("fan_printer_min_speed"));
        expected_default = "15.000000";
        expected_bridge = "0.000000";
    }
    SECTION("Printer minimum above the default speed") {
        config.set_key_value("fan_printer_min_speed", new ConfigOptionInt(30));
        expected_default = expected_bridge = "30.000000";
    }

    const std::string settings = export_prusa_settings(config);
    CHECK(settings.find("; min_fan_speed = " + expected_default + "\n") != std::string::npos);
    CHECK(settings.find("; bridge_fan_speed = " + expected_bridge + "\n") != std::string::npos);
}

// Export zero when default_acceleration is absent, and resolve the percentage when it is present.
TEST_CASE("3MF exports relative accelerations with or without a default acceleration", "[3mf]")
{
    DynamicPrintConfig config;
    config.set_key_value("first_layer_acceleration_over_raft", new ConfigOptionFloatOrPercent(50, true));
    config.set_key_value("perimeter_acceleration", new ConfigOptionFloatOrPercent(50, true));
    std::string expected;
    SECTION("No default acceleration") {
        REQUIRE_FALSE(config.has("default_acceleration"));
        expected = "0";
    }
    SECTION("Explicit default acceleration") {
        config.set_key_value("default_acceleration", new ConfigOptionFloatOrPercent(1200, false));
        expected = "600.000000";
    }

    const std::string settings = export_prusa_settings(config);
    CHECK(settings.find("; first_layer_acceleration_over_raft = " + expected + "\n") != std::string::npos);
    CHECK(settings.find("; perimeter_acceleration = " + expected + "\n") != std::string::npos);
}

// Export zero when bridge_speed is absent, and resolve the percentage when it is present.
TEST_CASE("3MF exports relative overhang speed with or without a bridge speed", "[3mf]")
{
    DynamicPrintConfig config;
    config.set_key_value("overhangs_speed", new ConfigOptionFloatOrPercent(50, true));
    std::string expected;
    SECTION("No bridge speed") {
        REQUIRE_FALSE(config.has("bridge_speed"));
        expected = "0";
    }
    SECTION("Explicit bridge speed") {
        config.set_key_value("bridge_speed", new ConfigOptionFloatOrPercent(40, false));
        expected = "20.000000";
    }

    const std::string settings = export_prusa_settings(config);
    CHECK(settings.find("; overhangs_speed = " + expected + "\n") != std::string::npos);
}

// Each path is stored once even when parts share it, and each part reloads the first entry at its path.
TEST_CASE("3MF stores a shared emboss SVG source once and reloads repeated entries", "[3mf][emboss]")
{
    const std::string svg_path = "3D/star.svg";
    const std::shared_ptr<std::string> svg_text = std::make_shared<std::string>(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"20mm\" height=\"20mm\" viewBox=\"0 0 20 20\">"
        "<path d=\"M10 1 L19 19 L1 19 Z\" fill=\"black\"/></svg>");
    const std::string other_svg_path = "3D/circle.svg";
    const std::shared_ptr<std::string> other_svg_text = std::make_shared<std::string>(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"20mm\" height=\"20mm\" viewBox=\"0 0 20 20\">"
        "<circle cx=\"10\" cy=\"10\" r=\"8\"/></svg>");
    Model model;
    ModelObject *object = model.add_object("cube", "cube.stl", make_cube(20, 20, 20));
    object->add_instance();
    object->add_volume(make_cube(5, 5, 5));
    object->add_volume(make_cube(3, 3, 3));
    const ModelVolume *other_volume = object->add_volume(make_cube(4, 4, 4));
    for (ModelVolume *volume : object->volumes) {
        EmbossShape shape;
        shape.svg_file = EmbossShape::SvgFile{};
        shape.svg_file->path_in_3mf = volume == other_volume ? other_svg_path : svg_path;
        shape.svg_file->file_data = volume == other_volume ? other_svg_text : svg_text;
        volume->emboss_shape = std::move(shape);
    }
    // The first part names the shared source but has neither its bytes nor a disk path.
    object->volumes.front()->emboss_shape->svg_file->file_data.reset();

    PresetTest::TemporaryDirectory directory;
    const std::string stored = (directory.path() / "shared_svg.3mf").u8string();
    DynamicPrintConfig config;
    REQUIRE(store_3mf(stored.c_str(), &model, &config));
    CHECK(count_archive_entries(stored, svg_path) == 1);
    CHECK(count_archive_entries(stored, other_svg_path) == 1);
    const std::string repeated = (directory.path() / "repeated_svg.3mf").u8string();
    copy_archive_repeating_entry(stored, repeated, svg_path);
    REQUIRE(count_archive_entries(repeated, svg_path) == 2);

    for (const std::string &path : {stored, repeated}) {
        CAPTURE(path);
        Model loaded;
        DynamicPrintConfig loaded_config;
        ConfigSubstitutionContext substitutions{ForwardCompatibilitySubstitutionRule::Disable};
        REQUIRE(load_3mf(path.c_str(), loaded_config, substitutions, &loaded, false, false));
        REQUIRE(loaded.objects().size() == 1);
        const ModelVolumePtrs &volumes = loaded.objects().front().volumes;
        REQUIRE(volumes.size() == object->volumes.size());
        for (size_t index = 0; index < volumes.size(); ++index) {
            CAPTURE(index);
            const ModelVolume *volume = volumes[index];
            const EmbossShape::SvgFile &expected = *object->volumes[index]->emboss_shape->svg_file;
            REQUIRE(volume->emboss_shape.has_value());
            REQUIRE(volume->emboss_shape->svg_file.has_value());
            CHECK(volume->emboss_shape->svg_file->path_in_3mf == expected.path_in_3mf);
            REQUIRE(volume->emboss_shape->svg_file->file_data != nullptr);
            CHECK(*volume->emboss_shape->svg_file->file_data ==
                  *(expected.path_in_3mf == other_svg_path ? other_svg_text : svg_text));
        }
    }
}

// Without filepath3mf (archive path), the parser returns the shape but omits svg_file.
TEST_CASE("3MF shape parser drops an SVG reference without an archive path", "[3mf][emboss]")
{
    const char *local_only[] = {"filepath", "C:/missing.svg"};
    std::optional<EmbossShape> shape = read_emboss_shape(local_only, 2);
    REQUIRE(shape.has_value());
    CHECK_FALSE(shape->svg_file.has_value());

    // With filepath3mf present, svg_file keeps both the disk and archive paths.
    const char *with_archive[] = {"filepath", "C:/missing.svg", "filepath3mf", "3D/source.svg"};
    shape = read_emboss_shape(with_archive, 4);
    REQUIRE(shape.has_value());
    REQUIRE(shape->svg_file.has_value());
    CHECK(shape->svg_file->path == "C:/missing.svg");
    CHECK(shape->svg_file->path_in_3mf == "3D/source.svg");
}

// Saving keeps the SVG reference without embedding source bytes that are not in the model.
TEST_CASE("3MF omits an emboss SVG source that is only on disk", "[3mf][emboss]")
{
    PresetTest::TemporaryDirectory directory;
    const std::filesystem::path source = directory.path() / "source.svg";
    std::ofstream svg_file(source);
    svg_file << "<svg xmlns=\"http://www.w3.org/2000/svg\"/>";
    svg_file.close();
    REQUIRE(svg_file.good());

    Model model;
    ModelObject *object = model.add_object("cube", "cube.stl", make_cube(20, 20, 20));
    object->add_instance();
    EmbossShape shape;
    const std::string archive_path = "3D/source.svg";
    shape.svg_file = EmbossShape::SvgFile{source.u8string(), archive_path};
    object->volumes.front()->emboss_shape = std::move(shape);

    const std::string stored = (directory.path() / "disk_only_svg.3mf").u8string();
    DynamicPrintConfig config;
    REQUIRE(store_3mf(stored.c_str(), &model, &config));
    CHECK(count_archive_entries(stored, archive_path) == 0);

    Model loaded;
    DynamicPrintConfig loaded_config;
    ConfigSubstitutionContext substitutions{ForwardCompatibilitySubstitutionRule::Disable};
    REQUIRE(load_3mf(stored.c_str(), loaded_config, substitutions, &loaded, false, false));
    REQUIRE(loaded.objects().size() == 1);
    const ModelVolumePtrs &volumes = loaded.objects().front().volumes;
    REQUIRE(volumes.size() == 1);
    REQUIRE(volumes.front()->emboss_shape.has_value());
    const std::optional<EmbossShape::SvgFile> &loaded_svg = volumes.front()->emboss_shape->svg_file;
    REQUIRE(loaded_svg.has_value());
    CHECK(loaded_svg->path_in_3mf == archive_path);
    CHECK(loaded_svg->file_data == nullptr);
}

namespace {
std::string export_prusa_settings(const DynamicPrintConfig &config)
{
    Model model;
    model.add_object("cube", "cube.stl", make_cube(10, 10, 10))->add_instance();
    PresetTest::TemporaryDirectory directory;
    const std::string stored = (directory.path() / "settings.3mf").u8string();
    REQUIRE(store_3mf(stored.c_str(), &model, &config));

    // Loading the project normally reads SuperSlicer's settings instead of the converted ones.
    ZipReader reader(stored);
    REQUIRE(reader.success());
    const int index = mz_zip_reader_locate_file(&reader.archive, "Metadata/Slic3r_PE.config", nullptr, 0);
    REQUIRE(index >= 0);
    mz_zip_archive_file_stat stat;
    REQUIRE(mz_zip_reader_file_stat(&reader.archive, index, &stat));
    std::string settings(stat.m_uncomp_size, '\0');
    REQUIRE(mz_zip_reader_extract_to_mem(&reader.archive, index, settings.data(), settings.size(), 0));
    return settings;
}

size_t count_archive_entries(const std::string &path, const std::string &name)
{
    ZipReader reader(path);
    REQUIRE(reader.success());
    size_t count = 0;
    for (mz_uint index = 0; index < mz_zip_reader_get_num_files(&reader.archive); ++index) {
        mz_zip_archive_file_stat stat;
        REQUIRE(mz_zip_reader_file_stat(&reader.archive, index, &stat));
        if (name == stat.m_filename)
            ++count;
    }
    return count;
}

void copy_archive_repeating_entry(const std::string &source, const std::string &target, const std::string &name)
{
    ZipReader reader(source);
    REQUIRE(reader.success());
    const int first = mz_zip_reader_locate_file(&reader.archive, name.c_str(), nullptr, 0);
    REQUIRE(first >= 0);
    const std::string second_svg = "<svg xmlns=\"http://www.w3.org/2000/svg\"/>";
    mz_zip_archive writer;
    mz_zip_zero_struct(&writer);
    REQUIRE(open_zip_writer(&writer, target));
    // Close the archive if an assertion stops the copy, without deleting the stack object.
    std::unique_ptr<mz_zip_archive, decltype(&close_zip_writer)> close_on_failure(&writer, &close_zip_writer);
    for (mz_uint index = 0; index < mz_zip_reader_get_num_files(&reader.archive); ++index) {
        REQUIRE(mz_zip_writer_add_from_zip_reader(&writer, &reader.archive, index));
        if (index == static_cast<mz_uint>(first))
            REQUIRE(mz_zip_writer_add_mem(&writer, name.c_str(), second_svg.data(), second_svg.size(), MZ_DEFAULT_COMPRESSION));
    }
    REQUIRE(mz_zip_writer_finalize_archive(&writer));
    REQUIRE(close_zip_writer(close_on_failure.release()));
}
}
