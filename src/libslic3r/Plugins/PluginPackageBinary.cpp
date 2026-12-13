#include "PluginPackageBinary.hpp"

#include <boost/endian/conversion.hpp>
#include <boost/filesystem/fstream.hpp>

#include <cstdint>
#include <cstring>

// Package readers can use these checks to distinguish an unexpected file format
// from a library built for another CPU. The target system selects the format:
// Windows uses PE, Linux uses ELF and macOS uses Mach-O. A universal Mach-O
// file has a table pointing to separate images called slices.
// The codes for x86-64 and Arm64, respectively, are 0x8664 and 0xaa64 in PE,
// 62 and 183 in ELF, and 0x01000007 and 0x0100000c in Mach-O.
//
//   check_binary opens one stream and measures the file once, without executing code.
//     read_at reads the DOS and PE headers (Windows) or the ELF header (Linux).
//     check_macho checks a single Mach-O header or a universal table and each image header.
//       read_at fetches the initial header, the table and image headers, never image bodies.
//
// Even the largest inspection requests only 32 + 16 * (32 + 32) bytes.
// Header checks cannot establish whether the library will load or run.

namespace Slic3r::PluginPackage {
namespace {

using namespace boost::endian;

// Seek to a byte offset and fill count bytes of the caller's buffer, using
// the file length measured by the caller. Return false for an out-of-file
// range, a failed seek or a short read; on false, the stream state and part
// of the buffer may have changed.
bool read_at(std::istream &file, uint64_t length, uint64_t offset, unsigned char *buffer, size_t count);

// Check a single Mach-O header or a universal table and every image header.
// Compare CPU families with expected, ignoring subtypes.
// Return FormatOrReadError if any image range leaves the file or overlaps
// another image, if an image header cannot be read or has an unexpected
// signature, or if an image CPU differs from its table entry, even when
// another image matches.
BinaryStatus check_macho(std::istream &file, uint64_t length, uint32_t expected);

} // namespace

BinaryStatus check_binary(const boost::filesystem::path &library, Target target)
{
    boost::filesystem::ifstream file(library, std::ios::binary | std::ios::ate);
    const std::streamoff end = file.tellg();
    if (end < 0)
        return BinaryStatus::FormatOrReadError;
    const uint64_t length = static_cast<uint64_t>(end);
    unsigned char header[64];
    bool matches;
    switch (target) {
    case Target::WindowsX64:
    case Target::WindowsArm64: {
        // The DOS header points to the PE signature, file header and optional header.
        if (!read_at(file, length, 0, header, sizeof header) || std::memcmp(header, "MZ", 2) != 0)
            return BinaryStatus::FormatOrReadError;
        const uint32_t offset = load_little_u32(header + 60);
        if (offset < sizeof header || !read_at(file, length, offset, header, 26) ||
            std::memcmp(header, "PE\0\0", 4) != 0 || load_little_u16(header + 24) != 0x20b)
            return BinaryStatus::FormatOrReadError;
        // Check that the PE32+ optional header fits in the file without reading
        // the rest of the optional header.
        const uint16_t optional_size = load_little_u16(header + 20);
        if (optional_size < 112 || optional_size > length - offset - 24)
            return BinaryStatus::FormatOrReadError;
        matches = load_little_u16(header + 4) == (target == Target::WindowsX64 ? 0x8664 : 0xaa64);
        break;
    }
    case Target::LinuxX64:
    case Target::LinuxArm64:
        // ELF class 2 and encoding 1 identify a little-endian 64-bit header.
        if (!read_at(file, length, 0, header, sizeof header) || std::memcmp(header, "\x7f" "ELF\x02\x01", 6) != 0)
            return BinaryStatus::FormatOrReadError;
        matches = load_little_u16(header + 18) == (target == Target::LinuxX64 ? 62 : 183);
        break;
    case Target::MacosX64:
    case Target::MacosArm64:
        return check_macho(file, length, target == Target::MacosX64 ? 0x01000007 : 0x0100000c);
    default:
        return BinaryStatus::FormatOrReadError;
    }
    return matches ? BinaryStatus::Compatible : BinaryStatus::CpuIncompatible;
}

namespace {

bool read_at(std::istream &file, uint64_t length, uint64_t offset, unsigned char *buffer, size_t count)
{
    return offset <= length && count <= length - offset &&
           file.seekg(static_cast<std::streamoff>(offset)) &&
           file.read(reinterpret_cast<char *>(buffer), static_cast<std::streamsize>(count));
}

BinaryStatus check_macho(std::istream &file, uint64_t length, uint32_t expected)
{
    constexpr uint32_t magic64 = 0xfeedfacf;
    unsigned char header[32];
    if (!read_at(file, length, 0, header, sizeof header))
        return BinaryStatus::FormatOrReadError;
    if (load_little_u32(header) == magic64)
        return load_little_u32(header + 4) == expected ? BinaryStatus::Compatible : BinaryStatus::CpuIncompatible;

    // Both universal formats use big-endian tables, unlike the individual images.
    const uint32_t magic = load_big_u32(header);
    const bool wide = magic == 0xcafebabf;
    constexpr size_t max_slices = 16;
    const uint32_t count = load_big_u32(header + 4);
    if ((!wide && magic != 0xcafebabe) || count == 0 || count > max_slices)
        return BinaryStatus::FormatOrReadError;
    const size_t stride = wide ? 32 : 20;
    unsigned char table[max_slices * 32];
    if (!read_at(file, length, 8, table, count * stride))
        return BinaryStatus::FormatOrReadError;

    // Keep validated ranges so two entries cannot claim overlapping parts of the file.
    uint64_t starts[max_slices], ends[max_slices];
    bool matches = false;
    for (size_t i = 0; i < count; ++i) {
        const unsigned char *entry = table + i * stride;
        const uint64_t offset = wide ? load_big_u64(entry + 8) : load_big_u32(entry + 8);
        const uint64_t size = wide ? load_big_u64(entry + 16) : load_big_u32(entry + 12);
        if (offset < 8 + count * stride || offset > length || size < sizeof header || size > length - offset)
            return BinaryStatus::FormatOrReadError;
        starts[i] = offset;
        ends[i] = offset + size;
        for (size_t j = 0; j < i; ++j)
            if (starts[i] < ends[j] && starts[j] < ends[i])
                return BinaryStatus::FormatOrReadError;

        // The table alone cannot establish which CPU the slice actually names.
        const uint32_t cpu = load_big_u32(entry);
        if (!read_at(file, length, offset, header, sizeof header) ||
            load_little_u32(header) != magic64 || load_little_u32(header + 4) != cpu)
            return BinaryStatus::FormatOrReadError;
        matches |= cpu == expected;
    }
    return matches ? BinaryStatus::Compatible : BinaryStatus::CpuIncompatible;
}

} // namespace
} // namespace Slic3r::PluginPackage
