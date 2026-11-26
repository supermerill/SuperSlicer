/**
* Ported from xs/t/09_polyline.t
*/
#include <catch2/catch.hpp>

#include "libslic3r/Point.hpp"
#include "libslic3r/Polyline.hpp"

using namespace Slic3r;

struct PolylineTestCase {
    Polyline polyline{
        {100, 100},
        {200, 100},
        {200, 200}
    };
};

TEST_CASE_METHOD(PolylineTestCase, "Lines can be retrieved", "[Polyline]") {

    CHECK(polyline.lines() == Lines{
        {{100, 100}, {200, 100}},
        {{200, 100}, {200, 200}},
    });
}

TEST_CASE_METHOD(PolylineTestCase, "Clip", "[Polyline]") {
    const double len = polyline.length();
    polyline.clip_end(len/3);
    CHECK(std::abs(polyline.length() - 2.0/3.0*len) < 1);
}

TEST_CASE_METHOD(PolylineTestCase, "Append", "[Polyline]") {
    Polyline tested_polyline{polyline};
    const Points appended_points = tested_polyline.points;
    tested_polyline.append(appended_points);
    Points expected{polyline.points};
    expected.insert(expected.end(), polyline.points.begin(), polyline.points.end());

    CHECK(tested_polyline.points == expected);
}

TEST_CASE_METHOD(PolylineTestCase, "Extend end", "[Polyline]") {
    CHECK(polyline.length() == 100*2);
    polyline.extend_end(50);
    CHECK(polyline.length() == 100*2 + 50);
}

TEST_CASE_METHOD(PolylineTestCase, "Extend start", "[Polyline]") {
    CHECK(polyline.length() == 100*2);
    polyline.extend_start(50);
    CHECK(polyline.length() == 100*2 + 50);
}

TEST_CASE_METHOD(PolylineTestCase, "Split", "[Polyline]") {
    Polyline p1;
    Polyline p2;
    const Point point{150, 100};
    polyline.split_at(point, &p1, &p2);
    CHECK(p1.size() == 2);
    CHECK(p2.size() == 3);
    CHECK(p1.last_point() == point);
    CHECK(p2.first_point() == point);
}

TEST_CASE_METHOD(PolylineTestCase, "Split at first point", "[Polyline]") {
    Polyline to_split{
        polyline.points[0],
        polyline.points[1],
        polyline.points[2],
        polyline.points[0]
    };
    Polyline p1;
    Polyline p2;
    to_split.split_at(to_split.first_point(), &p1, &p2);
    CHECK(p1.size() == 1);
    CHECK(p2.size() == 4);
}

SCENARIO("Simplify polyne, template", "[Polyline]")
{
    Points polyline{ {0,0}, {1000,0}, {2000,0}, {2000,1000}, {2000,2000}, {1000,2000}, {0,2000}, {0,1000}, {0,0} };
    WHEN("simplified with Douglas-Peucker with back inserter") {
        Points out;
        douglas_peucker(polyline.begin(), polyline.end(), std::back_inserter(out), 10);
        THEN("simplified correctly") {
            REQUIRE(out == Points{ {0,0}, {2000,0}, {2000,2000}, {0,2000}, {0,0} });
        }
    }
    WHEN("simplified with Douglas-Peucker in place") {
        Points out{ polyline };
        out.erase(douglas_peucker(out.begin(), out.end(), out.begin(), 10), out.end());
        THEN("simplified correctly") {
            REQUIRE(out == Points{ {0,0}, {2000,0}, {2000,2000}, {0,2000}, {0,0} });
        }
    }
}

SCENARIO("Simplify polyline", "[Polyline]")
{
    // Douglas-Peucker keeps a minimum tolerance of 100 units (0.1 um): coordinates are in millimeters.
    const auto p = [](double x, double y) { return Point::new_scale(x, y); };
    GIVEN("polyline 1") {
        auto polyline = Polyline{ p(0,0), p(1,0), p(2,0), p(2,1), p(2,2), p(1,2), p(0,2), p(0,1), p(0,0) };
        WHEN("simplified with Douglas-Peucker") {
            polyline.simplify(scale_d(1.));
            THEN("simplified correctly") {
                REQUIRE(polyline == Polyline{ p(0,0), p(2,0), p(2,2), p(0,2), p(0,0) });
            }
        }
    }
    GIVEN("polyline 2") {
        auto polyline = Polyline{ p(0,0), p(50,50), p(100,0), p(125,-25), p(150,50) };
        WHEN("simplified with Douglas-Peucker") {
            polyline.simplify(scale_d(25.));
            THEN("not simplified") {
                REQUIRE(polyline == Polyline{ p(0,0), p(50,50), p(125,-25), p(150,50) });
            }
        }
    }

    GIVEN("polyline 3") {
        auto polyline = Polyline{ p(0,0), p(100,0), p(50,10) };
        WHEN("simplified with Douglas-Peucker") {
            polyline.simplify(scale_d(25.));
            THEN("not simplified") {
                REQUIRE(polyline == Polyline{ p(0,0), p(100,0), p(50,10) });
            }
        }
    }

    GIVEN("polyline 4") {
        auto polyline = Polyline{ p(0,0), p(20,0), p(50,0), p(80,0), p(100,0) };
        WHEN("simplified with Douglas-Peucker") {
            polyline.simplify(scale_d(2.));
            THEN("not simplified") {
                REQUIRE(polyline == Polyline{ p(0,0), p(100,0) });
            }
        }
    }
}
