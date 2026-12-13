// Package readers can check an extracted native library against a known target
// from PluginPackageName.hpp before loading any code. For example:
//   const BinaryStatus status = check_binary(library, Target::LinuxArm64);
// The check compares the CPU family and inspects only these format fields:
//   Windows: MZ and PE signatures, PE offset, PE32+ marker and optional header size.
//   Linux: ELF signature, 64-bit class and little-endian byte order.
//   macOS: the signature for little-endian 64-bit Mach-O images. For universal
//   files, the check also verifies the table signature, image count (1 to 16),
//   image ranges (after the table, inside the file, without overlap) and
//   agreement between each image's CPU family and its table entry.
//   Fat32 and fat64 describe the width of offsets and sizes in the table,
//   not the width of the images.
// This check does not validate the whole file or establish whether the system
// can load the library, resolve its dependencies or use its interface.

#pragma once

#include <boost/filesystem/path.hpp>

#include "PluginPackageName.hpp"

namespace Slic3r::PluginPackage {

// After the format checks pass, Compatible means at least one image names
// the target CPU family and CpuIncompatible means none does. Open, size or
// read failures, unrecognized targets and failed format checks (including
// 32-bit images) give FormatOrReadError.
enum class BinaryStatus { Compatible, FormatOrReadError, CpuIncompatible };

// Check the library's headers without loading the library or testing CPU
// subtypes. Unreadable files return FormatOrReadError instead of throwing.
BinaryStatus check_binary(const boost::filesystem::path &library, Target target);

} // namespace Slic3r::PluginPackage
