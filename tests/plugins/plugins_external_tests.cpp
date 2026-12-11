#include <catch_main.hpp>

// Runs tests that need separately built plugin packages or the production host library.
//
//   main (catch_main.hpp): parse options, run matching cases, and return their status.
//     test_external_native_metadata.cpp: check metadata after a native registration failure.
//     test_external_polyholes.cpp: supply the package metadata and CLI test cases.
//     test_external_snapmaker.cpp: verify the repository archive and slice with it through the CLI.
