#include <catch2/catch.hpp>

#include <boost/endian/conversion.hpp>
#include <boost/filesystem.hpp>
#include <boost/filesystem/fstream.hpp>

#include <cstdint>
#include <vector>

#include "libslic3r/Plugins/PluginPackageBinary.hpp"

// Exercise check_binary on all six targets without a compiler for each
// system. The test files contain only synthetic headers and no code.
//
//   Single-image cases (PE, ELF, Mach-O) separate CPU mismatches from damaged headers.
//   The missing-file case calls check_binary directly.
//   Universal Mach-O cases call slices to build a synthetic file, then inspect
//   to test CPU selection and detect tables that disagree with their images.
//     inspect writes a randomly named file in the working directory, checks the
//     stream after close, calls check_binary and removes the file before
//     returning the status.

namespace {

using namespace Slic3r::PluginPackage;
using namespace boost::endian;
using Bytes = std::vector<unsigned char>;
constexpr uint32_t x64 = 0x01000007;
constexpr uint32_t arm64 = 0x0100000c;
constexpr BinaryStatus invalid = BinaryStatus::FormatOrReadError;

// Write bytes to a randomly named file and return the result of check_binary
// for target. An open, write or close failure stops the test before removal,
// leaving any partial file behind. Removal after check_binary must also succeed.
BinaryStatus inspect(const Bytes &bytes, Target target);

// Build count Mach-O headers of 32 bytes each with distinct subtypes. Images
// after the first use the second CPU. The table uses 64-bit offsets and sizes
// when wide is true and 32-bit fields otherwise.
Bytes slices(bool wide, uint32_t first, uint32_t second, uint32_t count = 2);

TEST_CASE("Plugin library headers identify the target system and CPU", "[plugins][plugin-layout]")
{
    CHECK(check_binary(boost::filesystem::unique_path(), Target::WindowsX64) == invalid);
    SECTION("Windows PE32+")
    {
        Bytes pe(128 + 24 + 112);
        pe[0] = 'M';
        pe[1] = 'Z';
        pe[60] = 128;
        pe[128] = 'P';
        pe[129] = 'E';
        pe[148] = 112;
        store_little_u16(&pe[152], 0x20b);
        store_little_u16(&pe[132], 0x8664);
        CHECK(inspect(pe, Target::WindowsX64) == BinaryStatus::Compatible);
        CHECK(inspect(pe, Target::WindowsArm64) == BinaryStatus::CpuIncompatible);
        CHECK(inspect(pe, Target::LinuxX64) == invalid);
        store_little_u16(&pe[132], 0xaa64);
        CHECK(inspect(pe, Target::WindowsArm64) == BinaryStatus::Compatible);
        CHECK(inspect(pe, Target::WindowsX64) == BinaryStatus::CpuIncompatible);
        pe[148] = 111;
        CHECK(inspect(pe, Target::WindowsArm64) == invalid);
        pe[148] = 112;
        pe[0] = 0;
        CHECK(inspect(pe, Target::WindowsArm64) == invalid);
        pe[0] = 'M';
        pe.pop_back();
        CHECK(inspect(pe, Target::WindowsArm64) == invalid);
        pe.push_back(0);
        pe[153] = 1;
        CHECK(inspect(pe, Target::WindowsArm64) == invalid);
        pe[153] = 2;
        pe[130] = 1;
        CHECK(inspect(pe, Target::WindowsArm64) == invalid);
        pe[130] = 0;
        store_little_u32(&pe[60], 0xffffffff);
        CHECK(inspect(pe, Target::WindowsArm64) == invalid);
        pe.resize(63);
        CHECK(inspect(pe, Target::WindowsArm64) == invalid);
    }
    SECTION("Linux ELF64")
    {
        Bytes elf{0x7f, 'E', 'L', 'F', 2, 1};
        elf.resize(64);
        elf[18] = 62;
        CHECK(inspect(elf, Target::LinuxX64) == BinaryStatus::Compatible);
        CHECK(inspect(elf, Target::LinuxArm64) == BinaryStatus::CpuIncompatible);
        CHECK(inspect(elf, Target::MacosX64) == invalid);
        elf[18] = 183;
        CHECK(inspect(elf, Target::LinuxArm64) == BinaryStatus::Compatible);
        CHECK(inspect(elf, Target::LinuxX64) == BinaryStatus::CpuIncompatible);
        elf[1] = 'X';
        CHECK(inspect(elf, Target::LinuxArm64) == invalid);
        elf[1] = 'E';
        elf[4] = 1;
        CHECK(inspect(elf, Target::LinuxArm64) == invalid);
        elf[4] = 2;
        elf[5] = 2;
        CHECK(inspect(elf, Target::LinuxArm64) == invalid);
        elf[5] = 1;
        elf.pop_back();
        CHECK(inspect(elf, Target::LinuxArm64) == invalid);
    }
    SECTION("macOS Mach-O")
    {
        Bytes image(32);
        store_little_u32(image.data(), 0xfeedfacf);
        store_little_u32(&image[4], x64);
        CHECK(inspect(image, Target::MacosX64) == BinaryStatus::Compatible);
        CHECK(inspect(image, Target::MacosArm64) == BinaryStatus::CpuIncompatible);
        CHECK(inspect(image, Target::WindowsX64) == invalid);
        store_little_u32(&image[4], arm64);
        CHECK(inspect(image, Target::MacosArm64) == BinaryStatus::Compatible);
        CHECK(inspect(image, Target::MacosX64) == BinaryStatus::CpuIncompatible);
        store_little_u32(image.data(), 0xfeedface);
        CHECK(inspect(image, Target::MacosArm64) == invalid);
        store_big_u32(image.data(), 0xfeedfacf);
        CHECK(inspect(image, Target::MacosArm64) == invalid);
        store_little_u32(image.data(), 0xfeedfacf);
        image.pop_back();
        CHECK(inspect(image, Target::MacosArm64) == invalid);
    }
}

TEST_CASE("Universal Mach-O tables must agree with the images they locate", "[plugins][plugin-layout]")
{
    for (bool wide : {false, true}) {
        CAPTURE(wide);
        Bytes both = slices(wide, x64, arm64);
        CHECK(inspect(both, Target::MacosX64) == BinaryStatus::Compatible);
        CHECK(inspect(both, Target::MacosArm64) == BinaryStatus::Compatible);
        const Bytes same = slices(wide, arm64, arm64);
        CHECK(inspect(same, Target::MacosArm64) == BinaryStatus::Compatible);
        CHECK(inspect(same, Target::MacosX64) == BinaryStatus::CpuIncompatible);

        // A matching first image must not hide a false claim about the second.
        store_little_u32(&both[164], x64);
        CHECK(inspect(both, Target::MacosX64) == invalid);
        CHECK(inspect(both, Target::MacosArm64) == invalid);
        both = slices(wide, x64, arm64);
        both[160] = 0;
        CHECK(inspect(both, Target::MacosArm64) == invalid);
        both = slices(wide, x64, arm64);
        both.pop_back();
        CHECK(inspect(both, Target::MacosArm64) == invalid);
        both.resize(40);
        CHECK(inspect(both, Target::MacosArm64) == invalid);
        CHECK(inspect(slices(wide, x64, arm64, 16), Target::MacosArm64) == BinaryStatus::Compatible);
        CHECK(inspect(slices(wide, x64, arm64, 17), Target::MacosArm64) == invalid);
        for (uint32_t count : {0u, 0xffffffffu}) {
            both = slices(wide, x64, arm64);
            store_big_u32(&both[4], count);
            CHECK(inspect(both, Target::MacosArm64) == invalid);
        }
    }

    Bytes narrow = slices(false, x64, arm64);
    store_big_u32(&narrow[20], 31);
    CHECK(inspect(narrow, Target::MacosX64) == invalid);
    store_big_u32(&narrow[20], 33);
    CHECK(inspect(narrow, Target::MacosX64) == invalid);
    store_big_u32(&narrow[20], 32);
    store_big_u32(&narrow[16], 8);
    CHECK(inspect(narrow, Target::MacosX64) == invalid);
    Bytes wide = slices(true, x64, arm64);
    store_big_u64(&wide[16], UINT64_MAX);
    CHECK(inspect(wide, Target::MacosX64) == invalid);
    store_big_u64(&wide[16], 128);
    store_big_u64(&wide[24], UINT64_MAX);
    CHECK(inspect(wide, Target::MacosX64) == invalid);
}

BinaryStatus inspect(const Bytes &bytes, Target target)
{
    const boost::filesystem::path path = boost::filesystem::unique_path("plugin-binary-%%%%-%%%%-%%%%");
    boost::filesystem::ofstream out(path, std::ios::binary);
    out.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    out.close();
    REQUIRE(out.good());
    const BinaryStatus status = check_binary(path, target);
    REQUIRE(boost::filesystem::remove(path));
    return status;
}

Bytes slices(bool wide, uint32_t first, uint32_t second, uint32_t count)
{
    // Two-image tests edit headers at 128 and 160. Larger examples reserve
    // enough space for the wider table before the first image.
    const uint32_t start = count == 2 ? 128 : 8 + count * 32;
    Bytes bytes(start + count * 32);
    store_big_u32(bytes.data(), wide ? 0xcafebabf : 0xcafebabe);
    store_big_u32(&bytes[4], count);
    for (uint32_t i = 0; i < count; ++i) {
        const uint32_t cpu = i == 0 ? first : second;
        const uint32_t offset = start + i * 32;
        unsigned char *entry = &bytes[8 + i * (wide ? 32 : 20)];
        store_big_u32(entry, cpu);
        store_big_u32(entry + 4, i);
        if (wide) {
            store_big_u64(entry + 8, offset);
            store_big_u64(entry + 16, 32);
        } else {
            store_big_u32(entry + 8, offset);
            store_big_u32(entry + 12, 32);
        }
        store_little_u32(&bytes[offset], 0xfeedfacf);
        store_little_u32(&bytes[offset + 4], cpu);
        store_little_u32(&bytes[offset + 8], i);
    }
    return bytes;
}

} // namespace
