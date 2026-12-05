#include <catch_main.hpp>

// Runs tests of external plugins: real packages loaded at runtime rather than compiled into plugins_tests.
//
//   main (catch_main.hpp): parse options, run matching cases, and return their status.
//     test_external_polyholes.cpp: supply the package metadata and CLI test cases.
//     test_external_snapmaker.cpp: verify the repository archive and slice with it through the CLI.
