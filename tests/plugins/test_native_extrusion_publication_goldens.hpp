// Exact fingerprints of role-query and clear/append/swap/copy/move traces on deterministic scratch trees.
// The test alpha-renames IDs and matches each trace name and snapshot count before
// comparing its digest. These values impose no order on independent Clipper islands.

#pragma once

#include <cstddef>

namespace Slic3r::Test {

struct NativeExtrusionPublicationGolden {
    const char *name;
    std::size_t snapshots;
    const char *digest;
};

inline constexpr NativeExtrusionPublicationGolden native_extrusion_publication_goldens[]{
    {"clear-empty", 6, "bd422ed2113df503a3c5cc4bba1cd5b89a48773c"},
    {"clear-full", 6, "05ad11cc8e7bb2ac24a93ae9df969dc7e0e7ccd9"},
    {"append-00", 6, "90625c46b5c53a4932fc71e57fcd1049dacd34c1"},
    {"append-01", 6, "017be91036280b16612c8bd7ed6ed87dc8c2ec5c"},
    {"append-10", 6, "096927074788939bec37e4a1d42b136fa77ee949"},
    {"append-11", 6, "17bc41d1bc3d720a746daf447a82388971c3e0a6"},
    {"swap-00", 6, "4e40da873eb7cbacd17599e690a93a0f0baae2f6"},
    {"swap-01", 6, "2150ce517e9d3758b9e225f6582f12d03b905241"},
    {"swap-10", 6, "dc22b43b712921948080b98fb0928f586805768a"},
    {"swap-11", 6, "fb1782be068f5cb7469e7bb04e4a61adc0596fb3"},
    {"clear-append-empty", 6, "05ad11cc8e7bb2ac24a93ae9df969dc7e0e7ccd9"},
    {"clear-append-full", 6, "ccb622a77893a6e262db5336b79b5f330f8b167c"},
    {"control-copy", 5, "ac14b7f41af63a36274d4d90fa917dc04fceea91"},
    {"control-move", 5, "ae9333862bfcd286ec10e2977d4e34cf1bd8390b"},
    {"role-empty", 1, "db2755a7ea25880aebd72a9d20051b8d2a82da4b"},
    {"role-empty-attributed", 1, "e8354573910e0d41bd62adba6ed04aaf646950a8"},
    {"role-homogeneous", 1, "f60e0d102101ff2abdbbc3896e03482df0dc540f"},
    {"role-mixed", 1, "c2b184f38626c00275a5c03f7e5541b314c5d2d6"},
    {"role-root-opposite", 1, "d3856a46ebefacd2dd1e164a12f8c65e4e0bc064"},
    {"role-root-concordant", 1, "d9faa26b00350d2f49c0420e04594928770dffb6"},
    {"role-none-first", 1, "bc5fb2b699b22cb743bf480ee5880b233f3526fb"},
    {"role-none-last", 1, "e38aea229c869764bd7aba2d38e5ef073eb5c774"},
    {"role-attributed-nesting", 1, "6683b7c2cef23f42c8ef211cc614e45ef7bf14fb"}
};

} // namespace Slic3r::Test
