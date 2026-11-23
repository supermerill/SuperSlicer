// Precompile stable C++ dependencies shared by plugin test translation units.
// CMake force-includes this header; test sources still include what they use.
#ifndef slic3r_plugins_test_pch_hpp_
#define slic3r_plugins_test_pch_hpp_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <boost/filesystem/path.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <tbb/parallel_for.h>
#include <catch2/catch.hpp>

#endif
