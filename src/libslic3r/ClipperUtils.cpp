///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/ Copyright (c) Prusa Research 2016 - 2023 Tomáš Mészáros @tamasmeszaros, Vojtěch Bubník @bubnikv, Pavel Mikuš @Godrak, Lukáš Matěna @lukasmatena, Lukáš Hejl @hejllukas, Filip Sykala @Jony01
///|/ Copyright (c) Slic3r 2013 - 2015 Alessandro Ranellucci @alranel
///|/ Copyright (c) 2015 Maksim Derbasov @ntfshard
///|/
///|/ ported from lib/Slic3r/Geometry/Clipper.pm:
///|/ Copyright (c) Prusa Research 2016 - 2022 Vojtěch Bubník @bubnikv
///|/ Copyright (c) Slic3r 2011 - 2014 Alessandro Ranellucci @alranel
///|/ Copyright (c) 2012 - 2013 Mike Sheldrake @mesheldrake
///|/
///|/ PrusaSlicer is released under the terms of the AGPLv3 or higher
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
// Converts slicer geometry to Clipper paths for boolean operations and offsets. Open-path clipping
// restores slicer coordinates and locates fragments by arc length (distance along the subject),
// through a per-subject segment index (SubjectSegments) that returns exactly what a full scan returns.
#include "ClipperUtils.hpp"

#include "Geometry.hpp"
#include "ShortestPath.hpp"
#include "Utils.hpp"

// #define CLIPPER_UTILS_TIMING

#ifdef CLIPPER_UTILS_TIMING
    // time limit for one ClipperLib operation (union / diff / offset), in ms
    #define CLIPPER_UTILS_TIME_LIMIT_DEFAULT 50
    #include <boost/current_function.hpp>
    #include "Timer.hpp"
    #define CLIPPER_UTILS_TIME_LIMIT_SECONDS(limit) Timing::TimeLimitAlarm time_limit_alarm(uint64_t(limit) * 1000000000l, BOOST_CURRENT_FUNCTION)
    #define CLIPPER_UTILS_TIME_LIMIT_MILLIS(limit) Timing::TimeLimitAlarm time_limit_alarm(uint64_t(limit) * 1000000l, BOOST_CURRENT_FUNCTION)
#else
    #define CLIPPER_UTILS_TIME_LIMIT_SECONDS(limit) do {} while(false)
    #define CLIPPER_UTILS_TIME_LIMIT_MILLIS(limit) do {} while(false)
#endif // CLIPPER_UTILS_TIMING

// #define CLIPPER_UTILS_DEBUG

#ifdef CLIPPER_UTILS_DEBUG
#include "SVG.hpp"
#endif /* CLIPPER_UTILS_DEBUG */

namespace Slic3r {

// A subject interval stores start and end distances along one subject path in slicer units.
using SubjectInterval = std::pair<double, double>;
// Returns owned inside/outside fragments from borrowed providers, dropping tiny covered intervals.
template<typename PathsProvider1, typename PathsProvider2>
static std::pair<Polylines, Polylines> _split_pl(PathsProvider1 &&subject, PathsProvider2 &&clip);
class SubjectSegments;
// Orients owned fragments and rejoins nearby intervals; subject and optional gap output are borrowed.
static void _clipper_pl_rejoin(Polylines &pieces, const Points &subject, std::vector<SubjectInterval> *gaps);
// Orients a nondegenerate borrowed piece and returns its interval along the indexed subject.
static SubjectInterval _place_subject_piece(Polyline &piece, const SubjectSegments &subject);
// Returns the closest arc-length position of a borrowed point along the indexed subject.
static double _subject_position(const SubjectSegments &subject, const Point &pt);

#ifdef CLIPPER_UTILS_DEBUG
// For debugging the Clipper library, for providing bug reports to the Clipper author.
bool export_clipper_input_polygons_bin(const char *path, const ClipperLib::Paths &input_subject, const ClipperLib::Paths &input_clip)
{
    FILE *pfile = fopen(path, "wb");
    if (pfile == NULL)
        return false;

    uint32_t sz = uint32_t(input_subject.size());
    fwrite(&sz, 1, sizeof(sz), pfile);
    for (size_t i = 0; i < input_subject.size(); ++i) {
        const ClipperLib::Path &path = input_subject[i];
        sz = uint32_t(path.size());
        ::fwrite(&sz, 1, sizeof(sz), pfile);
        ::fwrite(path.data(), sizeof(ClipperLib::IntPoint), sz, pfile);
    }
    sz = uint32_t(input_clip.size());
    ::fwrite(&sz, 1, sizeof(sz), pfile);
    for (size_t i = 0; i < input_clip.size(); ++i) {
        const ClipperLib::Path &path = input_clip[i];
        sz = uint32_t(path.size());
        ::fwrite(&sz, 1, sizeof(sz), pfile);
        ::fwrite(path.data(), sizeof(ClipperLib::IntPoint), sz, pfile);
    }
    ::fclose(pfile);
    return true;

err:
    ::fclose(pfile);
    return false;
}
#endif /* CLIPPER_UTILS_DEBUG */

namespace ClipperUtils {
    Points EmptyPathsProvider::s_empty_points;
    Points SinglePathProvider::s_end;

    // Clip source polygon to be used as a clipping polygon with a bouding box around the source (to be clipped) polygon.
    // Useful as an optimization for expensive ClipperLib operations, for example when clipping source polygons one by one
    // with a set of polygons covering the whole layer below.
    inline void clip_clipper_polygon_with_subject_bbox_new(const Polygon &src, BoundingBox bbox, Points &out)
    {
        // note: complexity in O(n), n = src.size()

        out.clear();
        const size_t cnt = src.size();
        if (cnt < 3) {
            return;
        }

        // to allow crossing at different position.
        //bbox.offset(SCALED_EPSILON/3);

        enum class Side : int {
            Left   = 1,
            Right  = 2,
            Top    = 4,
            Bottom = 8
        };

        // note: can/should be put out of this method in a static cache.
        int side_sides[11];
        side_sides[int(Side::Left)] = (int(Side::Bottom) + int(Side::Top));
        side_sides[int(Side::Right)] = (int(Side::Bottom) + int(Side::Top));
        side_sides[int(Side::Top)] = (int(Side::Left) + int(Side::Right));
        side_sides[int(Side::Bottom)] = (int(Side::Left) + int(Side::Right));

        std::function<Point(const BoundingBox &)> get_corner[11];
        get_corner[int(Side::Left) + int(Side::Top)] = 
            [](const BoundingBox &bb) { return Point(bb.min.x(), bb.max.y()); };
        get_corner[int(Side::Left) + int(Side::Bottom)] =
            [](const BoundingBox &bb) { return bb.min; };
        get_corner[int(Side::Right) + int(Side::Top)] =
            [](const BoundingBox &bb) { return bb.max; };
        get_corner[int(Side::Right) + int(Side::Bottom)] =
            [](const BoundingBox &bb) { return Point(bb.max.x(), bb.min.y()); };
        
        auto sides = [bbox](const Point &p) {
            return  int(p.x() < bbox.min.x()) * int(Side::Left) +
                    int(p.x() > bbox.max.x()) * int(Side::Right) +
                    int(p.y() < bbox.min.y()) * int(Side::Bottom) +
                    int(p.y() > bbox.max.y()) * int(Side::Top);
        };
        auto bb_sides = [bbox](const Point &p) {
            return  int(p.x() <= bbox.min.x()) * int(Side::Left) +
                    int(p.x() >= bbox.max.x()) * int(Side::Right) +
                    int(p.y() <= bbox.min.y()) * int(Side::Bottom) +
                    int(p.y() >= bbox.max.y()) * int(Side::Top);
        };
        auto nb_sides = [bbox](const Point &p) {
            return  int(p.x() <= bbox.min.x()) +
                    int(p.x() >= bbox.max.x()) +
                    int(p.y() <= bbox.min.y()) +
                    int(p.y() >= bbox.max.y());
        };
        auto count_sides = [bbox](const int sides) {
            return  int((sides & int(Side::Left)) != 0) +
                    int((sides & int(Side::Right)) != 0) +
                    int((sides & int(Side::Top)) != 0) +
                    int((sides & int(Side::Bottom)) != 0);
        };
        // more like "in bbox infinite lines"
        // to be sure your are in the bbox border, you need 'in_bbox(pt) && sides(pt) == 0'
        auto in_bbox = [bbox](const Point &p) {
            return  int(p.x() == bbox.min.x()) +
                    int(p.x() == bbox.max.x()) +
                    int(p.y() == bbox.min.y()) +
                    int(p.y() == bbox.max.y());
        };
        // move point in bbox border out of it. Makes evrything simplier.
        auto get_good_src_pt = [bbox, &in_bbox](const Point &p) -> Point {
            if (in_bbox(p)) {
                Point pt = p;
                if(pt.x() == bbox.min.x()) pt.x()--;
                if(pt.x() == bbox.max.x()) pt.x()++;
                if(pt.y() == bbox.min.y()) pt.y()--;
                if(pt.y() == bbox.max.y()) pt.y()++;
                return pt;
            } else {
                return p;
            }
        };

        // precomputed bb polygon, to compute intersection with lines.
        Polygon bb_polygon = bbox.polygon();
        assert(bb_polygon.is_counter_clockwise());

        // collection to follow the path around the bb
        std::vector<int> bb_path;
        int sides_this;
        bool need_remove_duplicates = false;
        Points intersections; // buffer
        size_t prev_i = size_t(-1);
        size_t i_end = size_t(-1);
        int side_start = 0;
        // find a good start point
        for (size_t i = 0; i < cnt; ++i) {
            if (bb_sides(src[i]) == 0) {
                i_end = cnt + i + 1;
                prev_i = i;
                break;
            }
        }
        if (i_end == size_t(-1)) {
            // can't find a good point -> all points are outside
            BoundingBox bb_src(src.points);
                // bb_src.overlap(bbox) -> bbox can be inside src, or maybe not.
            if (bb_src.overlap(bbox)) {
                //find an intersection, add the point and start from here
                for (size_t i = 0, pi = cnt - 1; i < cnt; pi = i, ++i) {
                    assert(pi == cnt - 1 || pi == i-1);
                    Point pt_temp;
                    Point scr_i = get_good_src_pt(src[i]);
                    Point scr_pi = get_good_src_pt(src[pi]);
                    if (bb_polygon.intersection(Line(scr_pi,scr_i), &pt_temp)) {
                        // go out of bb
                        intersections.clear();
                        bb_polygon.intersections(Line(Line(scr_pi,scr_i)), &intersections);
                        if (intersections.size() == 1) {
                            // hit a corner, not interested, continue to search real intersection.
                            continue;
                        }
                        assert(intersections.size() == 2);
                        if (scr_i.distance_to_square(intersections.front()) < scr_i.distance_to_square(intersections.back())) {
                            // the order need to be src[prev_i] -> front -> back -> scr_i
                            std::reverse(intersections.begin(), intersections.end());
                        }
                        //go back into bb
                        out.push_back(intersections.front());
                        bb_path.clear();
                        side_start = bb_sides(intersections.front());
                        //go out of bb
                        out.push_back(intersections.back());
                        bb_path.push_back(bb_sides(intersections.back()));
                        // in unlucky, we are on a corner
                        if (count_sides(bb_path.back()) == 2) {
                            int front_side = bb_sides(intersections.front());
                            if ((front_side & bb_path.back()) != 0) {
                                bb_path.back() = bb_path.back() & (~front_side);
                            } else if(count_sides(front_side) == 1){
                                bb_path.back() = bb_path.back() & (~side_sides[front_side]);
                            } else {
                                // diagonal ...
                                bb_path.back() = bb_path.back() & (int(Side::Top) | int(Side::Bottom));
                            }
                        }
                        assert(count_sides(bb_path.back()) == 1);
                        assert(intersections.size() == 2);
                        i_end = cnt + i;
                        // i instead of i-1, because we already took care of the first segment
                        prev_i = i;
                        break;
                    }
                }
                if (i_end == size_t(-1)) {
                    //check if the bb is inside or outside
                    if (src.contains(bbox.min)) {
                        // no intersection and still inside: it's the bb.
                        out = std::move(bb_polygon.points);
                        // costly but sadly, can't avoid.
                        if (src.is_clockwise()) {
                            std::reverse(out.begin(), out.end());
                        }
                        Polygon ccw_src = src;
                        ccw_src.make_counter_clockwise();
                        Slic3r::Polygons polys = intersection(ccw_src, bbox.polygon());
                        if (src.is_clockwise() && !polys.empty()) {
                            polys[0].reverse();
                        }
                        assert(polys.size() == 1);
                    } else {
                        // snake around
                        Polygon ccw_src = src;
                        ccw_src.make_counter_clockwise();
                        Slic3r::Polygons polys = intersection(ccw_src, bbox.polygon());
                        assert(polys.empty());
                        // separate entities
                        out.clear();
                    }
                    return;
                }
            } else {
                Polygon ccw_src = src;
                ccw_src.make_counter_clockwise();
                Slic3r::Polygons polys = intersection(ccw_src, bbox.polygon());
                assert(polys.empty());
                // separate entities
                assert(out.empty());
                return;
            }
        }
        // ensure it's well initialized
        assert(sides(src[prev_i]) == 0 || (bb_path.size() == 1 && count_sides(bb_path.back()) == 1));
        // method to call when you switch side, it add/remove a corner
        auto add_corner = [&out, &src, &bb_path](const Point &pt_corner, int new_side) {
            if (!out.empty() && pt_corner == out.back()) {
                // same corner as previous -> we turn back (180°)
                if (bb_path.size() > 1 && bb_path[bb_path.size() - 2] == new_side) {
                    assert(bb_path.size() > 1);
                    assert(bb_path[bb_path.size() - 2] == new_side);
                    if (bb_path.size() > 1) {
                        // so remove it
                        out.pop_back();
                        bb_path.pop_back();
                    }
                } else {
                    // from/to corners
                    if (bb_path.size() == 1) {
                        // set the corner to our current side.
                        bb_path.clear();
                    }
                    bb_path.push_back(new_side);
                }
            } else {
                // change side
                assert(out.empty() || out.back() != pt_corner);
                out.push_back(pt_corner);
                bb_path.push_back(new_side);
            }
        };
        // main loop
        Point scr_prev_i = get_good_src_pt(src[prev_i]);
        for (size_t i_rollover = prev_i + 1; i_rollover < i_end; ++ i_rollover) {
            size_t i = i_rollover % cnt;
            Point scr_i = get_good_src_pt(src[i]);
            sides_this = sides(scr_i);
            if (sides_this == 0) {
                // point is in, it will be added
                if (!bb_path.empty()) {
                    // first, finish the trip outside the bb
                    assert(sides(scr_prev_i) != 0);
                    if (sides(scr_prev_i) != 0) {
                        Point pt_in_bb;
                        bool is_intersect = false;
                        if (in_bbox(scr_i)) {
                            assert(false);
                            out = src.points;
                            return;
                        }
                        is_intersect = bb_polygon.intersection(Line(scr_prev_i, scr_i), &pt_in_bb);
                        assert(is_intersect);
                        if (is_intersect) {
                            // check if went back over last/next corner
                            int intersect_side = bb_sides(pt_in_bb);
                            // if this intersection side isn't the same as the current one, we need to add the corner.
                            // note: if unlucky , we can hit a corner with the intersection
                            // (count_sides(intersect_side) > 1)
                            //   in this case, we don't  need to add an extra corner.
                            if (intersect_side != bb_path.back() && count_sides(intersect_side) == 1) {
                                // we need only one corner to go to intersect_side
                                assert((side_sides[bb_path.back()] & intersect_side) != 0);
                                if ((side_sides[bb_path.back()] & intersect_side) == 0) {
                                    out = src.points;
                                    return;
                                }
                                if ((side_sides[bb_path.back()] & intersect_side) != 0) {
                                    Point pt_corner = get_corner[intersect_side + bb_path.back()](bbox);
                                    if (!get_corner[intersect_side + bb_path.back()]) {
                                        out = src.points;
                                        return;
                                    }
                                    if (!out.empty() && pt_corner == out.back()) {
                                        out.pop_back();
                                    } else {
                                        assert(out.empty() || out.back() != pt_corner);
                                        out.push_back(pt_corner);
                                    }
                                }
                            }
                            // go in bb
                            if (out.empty() || out.back() != pt_in_bb) {
                                out.push_back(pt_in_bb);
                            } else {
                                // going back into the bbox by the same point, ignore it.
                            }
                            bb_path.clear();
                        } else {
                            bb_path.clear();
                        }
                    }
                }
                // add the current point
                assert(out.empty() || out.back() != scr_i);
                out.push_back(scr_i);
            } else {
                // point is out, it won't be added
                if (bb_path.empty()) {
                    assert(sides(scr_prev_i) == 0);
                    // start the trip outside the bb, add the point in the boundary
                    intersections.clear();
                    bool is_intersect = bb_polygon.intersections(Line(scr_prev_i, scr_i), &intersections);
                    assert(is_intersect);
                    if (intersections.size() == 1) {
                        assert((intersections.front() != scr_i));
                        if (in_bbox(scr_prev_i)) {
                            assert(false);
                            out = src.points;
                            return;
                        }
                        // intersection between a point inside and me outside
                        assert(bb_sides(scr_prev_i) == 0);
                        assert(out.empty() || out.back() != intersections.front());
                        out.push_back(intersections.front());
                        bb_path.push_back(sides_this & bb_sides(intersections.front()));
                        if (count_sides(bb_path.back()) == 2) {
                            // passing through the corner, unlucky
                            assert(bb_polygon.find_point(intersections.front()) != int(-1));
                            bb_path.back() = bb_path.back() & (int(Side::Bottom) | int(Side::Top));
                        }
                    } else {
                        assert(false);
                        //assert(intersections.size() == 2);
                        out = src.points;
                        return;
                    }
                    assert(count_sides(bb_path.back()) == 1);
                } else {
                    // continue the trip outside the bb.
                    // Check if we are going to another side, if so we to add the corner
                    if ((sides_this & bb_path.back()) != 0) {
                        // ~same side, don't do anything.
                    } else {
                        //be sure it doesn't cross the bb
                        Point pt_in_bb;
                        bool is_intersect = bb_polygon.intersection(Line(scr_prev_i, scr_i), &pt_in_bb);
                        if (is_intersect) {
                            // get both points
                            intersections.clear();
                            bb_polygon.intersections(Line(scr_prev_i, scr_i), &intersections);
                            if (intersections.size() == 1) {
                                // hit a corner, unlucky
                                assert(bb_polygon.find_point(pt_in_bb) >= 0);
                                intersections.push_back(intersections.front());
                            }
                            assert(intersections.size() == 2);
                            if (scr_i.distance_to_square(intersections.front()) < scr_i.distance_to_square(intersections.back())) {
                                // the order need to be scr_prev_i -> front -> back -> scr_i
                                std::reverse(intersections.begin(), intersections.end());
                            }
                            const int previous_side = bb_path.back();
                            const int front_intersect_sides = bb_sides(intersections.front());
                            // add another corner?
                            if ((bb_path.back() & front_intersect_sides) == 0) {
                                // basically, from a corner (count_sides=2) hit another side than the current one
                                assert(count_sides(front_intersect_sides) == 1);
                                Point pt_corner = get_corner[front_intersect_sides | bb_path.back()](bbox);
                                add_corner(pt_corner, front_intersect_sides);
                            }
                            //go back into bb (if not by the same ponit already used)
                            if (out.empty() || out.back() != intersections.front()) {
                                out.push_back(intersections.front());
                            }
                            bb_path.clear();
                            //go out of bb
                            if (out.back() != intersections.back()) {
                                out.push_back(intersections.back());
                            }
                            bb_path.push_back(bb_sides(intersections.back()));
                            // in unlucky, we are on a corner
                            if (count_sides(bb_path.back()) == 2) {
                                int front_side = bb_sides(intersections.front());
                                if (count_sides(front_side) != 2) {
                                    // only one corner
                                    if ((front_side & bb_path.back()) != 0) {
                                        bb_path.back() = bb_path.back() & (~front_side);
                                    } else if (count_sides(front_side) == 1) {
                                        bb_path.back() = bb_path.back() & (~side_sides[front_side]);
                                    } else {
                                        // diagonal
                                        bb_path.back() = 15 & (~(previous_side | side_sides[previous_side]));
                                    }
                                } else {
                                    // both corner
                                    // choose one
                                    if ((previous_side & (int(Side::Left) | int(Side::Right))) == 0) {
                                        bb_path.back() = bb_path.back() & (int(Side::Left) | int(Side::Right));
                                    } else {
                                        bb_path.back() = bb_path.back() & (int(Side::Top) | int(Side::Bottom));
                                    }
                                }
                            }
                            assert(count_sides(bb_path.back()) == 1);
                        } else {
                            // switch side by going over the corner -> need to add the corner

                            // filter sides_this to only have one side, next to sides.back()
                            int this_single_side = sides_this & side_sides[bb_path.back()];
                            if (this_single_side == 0) {
                                // this line just goes from a corner to the opposite side, bypassing the intermediate side, and without intersecting the bbox
                                assert(count_sides(sides(scr_prev_i)) == 2);
                                assert(count_sides(sides_this) == 1);
                                // prevent old crash doesn't happen anymore.
                                assert(get_corner[sides(scr_prev_i)] != 0);
                                if (!get_corner[sides(scr_prev_i)]) {
                                    // this line goes from a side to the opposite, 
                                    // from a point in the periemter to a point in the perimeter.
                                    assert(false);
                                    out = src.points;
                                    return;
                                }
                                //add the first corner
                                Point pt_corner = get_corner[sides(scr_prev_i)](bbox);
                                int first_single_side = sides(scr_prev_i) & side_sides[sides_this];
                                assert(count_sides(first_single_side) == 1);
                                assert((side_sides[bb_path.back()] & first_single_side) != 0);
                                add_corner(pt_corner, first_single_side);
                                assert(count_sides(bb_path.back()) == 1);
                                // set the right side for the second one
                                this_single_side = sides_this;
                            }
                            // select corner to add
                            assert(count_sides(this_single_side) == 1);
                            assert((side_sides[bb_path.back()] & this_single_side) != 0);
                            Point pt_corner = get_corner[this_single_side | bb_path.back()](bbox);
                            add_corner(pt_corner, this_single_side);
                            assert(count_sides(bb_path.back()) == 1);
                        }
                    }
                }
            }
            assert(bb_path.empty() || count_sides(bb_path.back()) == 1);
            // update prev_i
            prev_i = i;
            scr_prev_i = scr_i;
        }

        if (side_start > 0) {
            // if end not on the same side as start, add a corner
            if ((bb_path.back() & side_start) == 0) {
                // basically, from a corner (count_sides=2) hit another side than the current one
                assert(count_sides(side_start) == 1);
                Point pt_corner = get_corner[side_start | bb_path.back()](bbox);
                add_corner(pt_corner, side_start);
            }
        }

        if (!out.empty() && out.front() == out.back()) {
            out.pop_back();
        }
        
        if (out.size() < 3) {
            out.clear();
            return;
        }

        //if ccw, then boundaries in CCW need to be moved a bit farther, so CW boundary won't be at the same pos.
        // can't avoid that. at least it's on 'out' and not on 'src'
        bool is_ccw = ClipperLib::Orientation(out);
        // test for an edge direction if on boundary
        auto is_good_move = [&bbox, &bb_sides, &count_sides, &in_bbox, is_ccw](const Point &pt1, Point &pt2) {
            assert(in_bbox(pt1));
            assert(in_bbox(pt2));
            int side = bb_sides(pt1) & bb_sides(pt2);
            assert(count_sides(side) <= 1);
            if (side == 0) {
                // intersect inside the bb, not a boundary
                return false;
            }else if (side == int(Side::Top)) {
                assert(pt1.x() != pt2.x());
                return is_ccw == (pt1.x() > pt2.x());
            } else if (side == int(Side::Bottom)) {
                assert(pt1.x() != pt2.x());
                return is_ccw == (pt1.x() < pt2.x());
            } else if (side == int(Side::Left)) {
                assert(pt1.y() != pt2.y());
                return is_ccw == (pt1.y() > pt2.y());
            } else {
                assert(side == int(Side::Right));
                assert(pt1.y() != pt2.y());
                return is_ccw == (pt1.y() < pt2.y());
            }
        };
        // to move out a point outside the boundary
        auto move_out = [&bbox, &bb_sides, &in_bbox](Point &pt, coord_t dist) {
            assert(in_bbox(pt));
            int pt_sides = bb_sides(pt);
            if ((pt_sides & int(Side::Top)) != 0) {
                // note: instead, you can also create a new point a bit farther away, that way the path isn't skwed at all.
                // it's also possible to offset the bbox at the very start, and move the other points inward, as they are less frequent.
                pt.y() += dist;
            }
            if ((pt_sides & int(Side::Bottom)) != 0) {
                pt.y() -= dist;
            }
            if ((pt_sides & int(Side::Left)) != 0) {
                pt.x() -= dist;
            }
            if ((pt_sides & int(Side::Right)) != 0) {
                pt.x() += dist;
            }
        };
        std::vector<size_t> start_stop_boundary;
        bool prev_bbox = false;
        bool also_move_prev = false;
        Point prev_pt_before_move;
        Point pt_first = out.front();
        out.push_back(out.front());
        // loop to move the point out of the boundary if they are in the right direction
        for (size_t i = 0, pi = out.size() - 1; i < out.size(); pi = i, ++i) {
            if (in_bbox(out[i])) {
                if (prev_bbox) {
                    if (is_good_move(prev_pt_before_move, out[i])) {
                        prev_pt_before_move = out[i];
                        //move out
                        move_out(out[i], SCALED_EPSILON / 3);
                        if (also_move_prev) {
                            move_out(out[pi], SCALED_EPSILON / 3);
                            also_move_prev = false;
                        }
                    } else {
                        also_move_prev = true;
                        prev_pt_before_move = out[i];
                    }
                } else {
                    prev_bbox = true;
                    also_move_prev = true;
                    prev_pt_before_move = out[i];
                }
            } else {
                prev_bbox = false;
            }
        }
        if (pt_first != out.back()) {
            out.front() = out.back();
        }
        out.pop_back();

        // clean a little
        // note: maybe shouldn't be done here, as most of the geometry transformation don't do that and let the caller do it.
        const distsqrf_t max_dist = SCALED_EPSILON * SCALED_EPSILON;
        for (size_t i = 0, pi = out.size() - 1; i < out.size(); pi = std::min(i, out.size() - 1), ++i) {
            if ((out[pi] - out[i]).squaredNorm() < max_dist) {
                if (in_bbox(out[i])) {
                    out.erase(out.begin() + pi);
                    if (pi < i) {
                        --i;
                    }
                } else {
                    out.erase(out.begin() + i);
                    --i;
                }
            }
        }

        // hack bugfix https://github.com/prusa3d/PrusaSlicer/issues/13356
        if (out.size() < 3) {
            out.clear();
            return;
        }

#ifdef _DEBUG
        Polygon pout(out);
        pout.assert_valid();
        assert(out.size() > 2 || out.empty());
#endif
    }
    
    // old version that can self-intersect, restricted now to polyline (don't use it if possible).
    template<typename PointsType>
    inline void clip_clipper_polyline_with_subject_bbox_templ(const PointsType &src, const BoundingBox &bbox, PointsType &out)
    {
        using PointType = typename PointsType::value_type;

        out.clear();
        const size_t cnt = src.size();
        if (cnt < 3)
            return;

        enum class Side {
            Left   = 1,
            Right  = 2,
            Top    = 4,
            Bottom = 8
        };

        auto sides = [bbox](const PointType &p) {
            return  int(p.x() < bbox.min.x()) * int(Side::Left) +
                    int(p.x() > bbox.max.x()) * int(Side::Right) +
                    int(p.y() < bbox.min.y()) * int(Side::Bottom) +
                    int(p.y() > bbox.max.y()) * int(Side::Top);
        };

        int sides_prev = sides(src.back());
        int sides_this = sides(src.front());
        const size_t last = cnt - 1;
        for (size_t i = 0; i < last; ++ i) {
            int sides_next = sides(src[i + 1]);
            if (// This point is inside. Take it.
                sides_this == 0 ||
                // Either this point is outside and previous or next is inside, or
                // the edge possibly cuts corner of the bounding box.
                (sides_prev & sides_this & sides_next) == 0) {
                out.emplace_back(src[i]);
                sides_prev = sides_this;
            } else {
                // All the three points (this, prev, next) are outside at the same side.
                // Ignore this point.
            }
            sides_this = sides_next;
        }

        // Never produce just a single point output polygon.
        if (!out.empty()) {
            if (int sides_next = sides(out.front());
                // The last point is inside. Take it.
                sides_this == 0 ||
                // Either this point is outside and previous or next is inside, or
                // the edge possibly cuts corner of the bounding box.
                (sides_prev & sides_this & sides_next) == 0) {
                out.emplace_back(src.back());
            }
        }
        // hack bugfix https://github.com/prusa3d/PrusaSlicer/issues/13356
        if(out.size() < 3)
            out.clear();
        assert(out.size() > 2 || out.empty());
    }

    void clip_clipper_polyline_with_subject_bbox(const Points &src, const BoundingBox &bbox, Points &out)
        { clip_clipper_polyline_with_subject_bbox_templ(src, bbox, out); }
    void clip_clipper_polyline_with_subject_bbox(const ZPoints &src, const BoundingBox &bbox, ZPoints &out)
        { clip_clipper_polyline_with_subject_bbox_templ(src, bbox, out); }

    template<typename PointsType>
    [[nodiscard]] PointsType clip_clipper_polyline_with_subject_bbox_templ(const PointsType &src, const BoundingBox &bbox)
    {
        PointsType out;
        clip_clipper_polyline_with_subject_bbox(src, bbox, out);
        return out;
    }

    [[nodiscard]] Points clip_clipper_polyline_with_subject_bbox(const Points &src, const BoundingBox &bbox)
        { return clip_clipper_polyline_with_subject_bbox_templ(src, bbox); }
    [[nodiscard]] ZPoints clip_clipper_polyline_with_subject_bbox(const ZPoints &src, const BoundingBox &bbox)
        { return clip_clipper_polyline_with_subject_bbox_templ(src, bbox); }

    inline void clip_clipper_polygon_with_subject_bbox(const Polygon &src, const BoundingBox &bbox, Points &out) {
        Polygon simpl = src;
        if (ensure_valid(simpl)) {
            clip_clipper_polygon_with_subject_bbox_new(simpl, bbox, out);
        }
    }

    void clip_clipper_polygon_with_subject_bbox(const Polygon &src, const BoundingBox &bbox, Polygon &out)
    {
        clip_clipper_polygon_with_subject_bbox(src, bbox, out.points);
    }

    [[nodiscard]] Polygon clip_clipper_polygon_with_subject_bbox(const Polygon &src, const BoundingBox &bbox)
    {
        Polygon out;
        clip_clipper_polygon_with_subject_bbox(src, bbox, out.points);
        return out;
    }

    [[nodiscard]] Polygons clip_clipper_polygons_with_subject_bbox(const Polygons &src, const BoundingBox &bbox)
    {
        Polygons out;
        out.reserve(src.size());
        for (const Polygon &p : src)
            out.emplace_back(clip_clipper_polygon_with_subject_bbox(p, bbox));
        out.erase(
            std::remove_if(out.begin(), out.end(), [](const Polygon &polygon) { return polygon.empty(); }),
            out.end());
        return out;
    }
    [[nodiscard]] Polygons clip_clipper_polygons_with_subject_bbox(const ExPolygon &src, const BoundingBox &bbox)
    {
        Polygons out;
        out.reserve(src.num_contours());
        out.emplace_back(clip_clipper_polygon_with_subject_bbox(src.contour, bbox));
        for (const Polygon &p : src.holes)
            out.emplace_back(clip_clipper_polygon_with_subject_bbox(p, bbox));
        out.erase(
            std::remove_if(out.begin(), out.end(), [](const Polygon &polygon) { return polygon.empty(); }),
            out.end());
        return out;
    }

    [[nodiscard]] Polygons clip_clipper_polygons_with_subject_bbox(const ExPolygons &src, const BoundingBox &bbox)
    {
        Polygons out;
        out.reserve(number_polygons(src));
        for (const ExPolygon &p : src) {
            Polygons temp = clip_clipper_polygons_with_subject_bbox(p, bbox);
            out.insert(out.end(), temp.begin(), temp.end());
        }
        out.erase(std::remove_if(out.begin(), out.end(), [](const Polygon &polygon) { return polygon.empty(); }),
                  out.end());
        return out;
    }

    [[nodiscard]] ExPolygons clip_clipper_expolygons_with_subject_bbox(const ExPolygons &src, const BoundingBox &bbox)
    {
        ExPolygons out;
        Polygons temp;
        out.reserve(number_polygons(src));
        for (const ExPolygon &exp : src) {
            temp.clear();
            temp.emplace_back();
            clip_clipper_polygon_with_subject_bbox(exp.contour, bbox, temp.back());
            if (temp.back().empty()) {
                // contour out of bounds, nothing is left.
                continue;
            } else if (temp.back().size() == exp.contour.size()) {
                //no modification
                out.push_back(exp);
                continue;
            }
            bool need_union = false;
            for (const Polygon &hole : exp.holes) {
                temp.emplace_back();
                clip_clipper_polygon_with_subject_bbox(hole, bbox, temp.back());
                if (temp.back().empty() ) {
                    // hole out of bounds, nothing is left.
                    temp.pop_back();
                } else if (temp.back().size() == exp.contour.size()) {
                    //no modification
                } else {
                    need_union = true;
                }
            }
            if (need_union) {
                append(out, union_ex(temp));
            } else {
                out.emplace_back();
                out.back().contour = temp.front();
                if (temp.size() > 1) {
                    out.back().holes.assign(temp.begin() + 1, temp.end());
                }
            }
        }
        return out;
    }

}


static ExPolygons PolyTreeToExPolygons(ClipperLib::PolyTree &&polytree)
{
    struct Inner {
        static void PolyTreeToExPolygonsRecursive(ClipperLib::PolyNode &&polynode, ExPolygons *expolygons)
        {  
            size_t cnt = expolygons->size();
            expolygons->resize(cnt + 1);
            (*expolygons)[cnt].contour.points = std::move(polynode.Contour);
            double area = std::abs((*expolygons)[cnt].contour.area());
            // I saw a clockwise artifact with 4 points
            if (!(*expolygons)[cnt].contour.is_counter_clockwise() &&
                ((*expolygons)[cnt].contour.size() < 5 ||
                 std::abs((*expolygons)[cnt].contour.area()) < (SCALED_EPSILON * SCALED_EPSILON * 10))) {
                assert( std::abs((*expolygons)[cnt].contour.area()) < SCALED_EPSILON * SCALED_EPSILON * SCALED_EPSILON);
                // error, delete.
                (*expolygons).pop_back();
                return;
            }
            // 3 points and two are too close
            if ((*expolygons)[cnt].contour.size() < 4) {
                if ((*expolygons)[cnt].contour[0].coincides_with_epsilon((*expolygons)[cnt].contour[2]) ||
                    (*expolygons)[cnt].contour[0].coincides_with_epsilon((*expolygons)[cnt].contour[1]) ||
                    (*expolygons)[cnt].contour[1].coincides_with_epsilon((*expolygons)[cnt].contour[2])) {
                    // error, delete.
                    (*expolygons).pop_back();
                    return;
                }
            }
            assert((*expolygons)[cnt].contour.is_counter_clockwise());
            (*expolygons)[cnt].holes.resize(polynode.ChildCount());
            for (int i = 0; i < polynode.ChildCount(); ++ i) {
                (*expolygons)[cnt].holes[i].points = std::move(polynode.Childs[i]->Contour);
                assert((*expolygons)[cnt].holes[i].is_clockwise());
                // Add outer polygons contained by (nested within) holes.
                for (int j = 0; j < polynode.Childs[i]->ChildCount(); ++ j)
                    PolyTreeToExPolygonsRecursive(std::move(*polynode.Childs[i]->Childs[j]), expolygons);
            }
        }

        static size_t PolyTreeCountExPolygons(const ClipperLib::PolyNode &polynode)
        {
            size_t cnt = 1;
            for (int i = 0; i < polynode.ChildCount(); ++ i) {
                for (int j = 0; j < polynode.Childs[i]->ChildCount(); ++ j)
                cnt += PolyTreeCountExPolygons(*polynode.Childs[i]->Childs[j]);
            }
            return cnt;
        }
    };

    ExPolygons retval;
    size_t cnt = 0;
    for (int i = 0; i < polytree.ChildCount(); ++ i)
        cnt += Inner::PolyTreeCountExPolygons(*polytree.Childs[i]);
    retval.reserve(cnt);
    for (int i = 0; i < polytree.ChildCount(); ++ i)
        Inner::PolyTreeToExPolygonsRecursive(std::move(*polytree.Childs[i]), &retval);
    return retval;
}

Polylines PolyTreeToPolylines(ClipperLib::PolyTree &&polytree)
{
    struct Inner {
        static void AddPolyNodeToPaths(ClipperLib::PolyNode &polynode, Polylines &out)
        {
            if (! polynode.Contour.empty())
                out.emplace_back(std::move(polynode.Contour));
            for (ClipperLib::PolyNode *child : polynode.Childs)
                AddPolyNodeToPaths(*child, out);
        }
    };

    Polylines out;
    out.reserve(polytree.Total());
    Inner::AddPolyNodeToPaths(polytree, out);
    return out;
}

#if 0
// Global test.
bool has_duplicate_points(const ClipperLib::PolyTree &polytree)
{
    struct Helper {
        static void collect_points_recursive(const ClipperLib::PolyNode &polynode, ClipperLib::Path &out) {
            // For each hole of the current expolygon:
            out.insert(out.end(), polynode.Contour.begin(), polynode.Contour.end());
            for (int i = 0; i < polynode.ChildCount(); ++ i)
                collect_points_recursive(*polynode.Childs[i], out);
        }
    };
    ClipperLib::Path pts;
    for (int i = 0; i < polytree.ChildCount(); ++ i)
        Helper::collect_points_recursive(*polytree.Childs[i], pts);
    return has_duplicate_points(std::move(pts));
}
#else
// Local test inside each of the contours.
bool has_duplicate_points(const ClipperLib::PolyTree &polytree)
{
    struct Helper {
        static bool has_duplicate_points_recursive(const ClipperLib::PolyNode &polynode) {
            if (has_duplicate_points(polynode.Contour))
                return true;
            for (int i = 0; i < polynode.ChildCount(); ++ i)
                if (has_duplicate_points_recursive(*polynode.Childs[i]))
                    return true;
            return false;
        }
    };
    ClipperLib::Path pts;
    for (int i = 0; i < polytree.ChildCount(); ++ i)
        if (Helper::has_duplicate_points_recursive(*polytree.Childs[i]))
            return true;
    return false;
}
#endif

// Offset CCW contours outside, CW contours (holes) inside.
// Don't calculate union of the output paths.
template<typename PathsProvider>
static ClipperLib::Paths raw_offset(PathsProvider &&paths, double offset, ClipperLib::JoinType joinType, double miterLimit, ClipperLib::EndType endType = ClipperLib::etClosedPolygon)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

    ClipperLib::ClipperOffset co;
    ClipperLib::Paths out;
    out.reserve(paths.size());
    ClipperLib::Paths out_this;
    if (joinType == jtRound)
        co.ArcTolerance = miterLimit;
    else
        co.MiterLimit = miterLimit;
    co.ShortestEdgeLength = std::abs(offset * ClipperOffsetShortestEdgeFactor);
    for (const ClipperLib::Path &path : paths) {
        co.Clear();
        // Execute reorients the contours so that the outer most contour has a positive area. Thus the output
        // contours will be CCW oriented even though the input paths are CW oriented.
        // Offset is applied after contour reorientation, thus the signum of the offset value is reversed.
        co.AddPath(path, joinType, endType);
        bool ccw = endType == ClipperLib::etClosedPolygon ? ClipperLib::Orientation(path) : true;
        co.Execute(out_this, ccw ? offset : - offset);
        if (! ccw) {
            // Reverse the resulting contours.
            for (ClipperLib::Path &path : out_this)
                std::reverse(path.begin(), path.end());
        }
        append(out, std::move(out_this));
    }
    return out;
}

// Offset outside by 10um, one by one.
template<typename PathsProvider>
static ClipperLib::Paths safety_offset(PathsProvider &&paths)
{
    return raw_offset(std::forward<PathsProvider>(paths), ClipperSafetyOffset, DefaultJoinType, DefaultMiterLimit);
}

template<class TResult, class TSubj, class TClip>
TResult clipper_do(
    const ClipperLib::ClipType     clipType,
    TSubj &&                       subject,
    TClip &&                       clip,
    const ClipperLib::PolyFillType fillType)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

    ClipperLib::Clipper clipper;
    clipper.AddPaths(std::forward<TSubj>(subject), ClipperLib::ptSubject, true);
    clipper.AddPaths(std::forward<TClip>(clip),    ClipperLib::ptClip,    true);
    TResult retval;
    clipper.Execute(clipType, retval, fillType, fillType);
    return retval;
}

template<class TResult, class TSubj, class TClip>
TResult clipper_do(
    const ClipperLib::ClipType     clipType,
    TSubj &&                       subject,
    TClip &&                       clip,
    const ClipperLib::PolyFillType fillType,
    const ApplySafetyOffset        do_safety_offset)
{
    // Safety offset only allowed on intersection and difference.
    assert(do_safety_offset == ApplySafetyOffset::No || clipType != ClipperLib::ctUnion);
    return do_safety_offset == ApplySafetyOffset::Yes ? 
        clipper_do<TResult>(clipType, std::forward<TSubj>(subject), safety_offset(std::forward<TClip>(clip)), fillType) :
        clipper_do<TResult>(clipType, std::forward<TSubj>(subject), std::forward<TClip>(clip), fillType);
}

template<class TResult, class TSubj>
TResult clipper_union(
    TSubj &&                       subject,
    // fillType pftNonZero and pftPositive "should" produce the same result for "normalized with implicit union" set of polygons
    const ClipperLib::PolyFillType fillType = ClipperLib::pftNonZero)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

    ClipperLib::Clipper clipper;
    clipper.AddPaths(std::forward<TSubj>(subject), ClipperLib::ptSubject, true);
    TResult retval;
    clipper.Execute(ClipperLib::ctUnion, retval, fillType, fillType);
    return retval;
}

// Perform union of input polygons using the positive rule, convert to ExPolygons.
//FIXME is there any benefit of not doing the boolean / using pftEvenOdd?
inline ExPolygons ClipperPaths_to_Slic3rExPolygons(const ClipperLib::Paths &input, bool do_union)
{
    return PolyTreeToExPolygons(clipper_union<ClipperLib::PolyTree>(input, do_union ? ClipperLib::pftNonZero : ClipperLib::pftEvenOdd));
}

template<typename PathsProvider>
static ClipperLib::Paths raw_offset_polyline(PathsProvider &&paths, double offset, ClipperLib::JoinType joinType, double miterLimit, ClipperLib::EndType end_type = ClipperLib::etOpenButt)
{
    assert(offset > 0);
    return raw_offset<PathsProvider>(std::forward<PathsProvider>(paths), offset, joinType, miterLimit, end_type);
}

template<class TResult, typename PathsProvider>
static TResult expand_paths(PathsProvider &&paths, double offset, ClipperLib::JoinType joinType, double miterLimit)
{
    assert(offset > 0);
    return clipper_union<TResult>(raw_offset(std::forward<PathsProvider>(paths), offset, joinType, miterLimit));
}

// used by shrink_paths()
template<class Container> static void remove_outermost_polygon(Container & solution);
template<> void remove_outermost_polygon<ClipperLib::Paths>(ClipperLib::Paths &solution)
    { if (! solution.empty()) solution.erase(solution.begin()); }
template<> void remove_outermost_polygon<ClipperLib::PolyTree>(ClipperLib::PolyTree &solution)
    { solution.RemoveOutermostPolygon(); }

template<class TResult, typename PathsProvider>
static TResult shrink_paths(PathsProvider &&paths, double offset, ClipperLib::JoinType joinType, double miterLimit)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

    assert(offset > 0);
    TResult out;
    if (auto raw = raw_offset(std::forward<PathsProvider>(paths), - offset, joinType, miterLimit); ! raw.empty()) {
        ClipperLib::Clipper clipper;
        clipper.AddPaths(raw, ClipperLib::ptSubject, true);
        ClipperLib::IntRect r = clipper.GetBounds();
        clipper.AddPath({ { r.left - 10, r.bottom + 10 }, { r.right + 10, r.bottom + 10 }, { r.right + 10, r.top - 10 }, { r.left - 10, r.top - 10 } }, ClipperLib::ptSubject, true);
        clipper.ReverseSolution(true);
        clipper.Execute(ClipperLib::ctUnion, out, ClipperLib::pftNegative, ClipperLib::pftNegative);
        remove_outermost_polygon(out);
    }
    return out;
}

template<class TResult, typename PathsProvider>
static TResult offset_paths(PathsProvider &&paths, double offset, ClipperLib::JoinType joinType, double miterLimit)
{
    assert(offset != 0);
    return offset > 0 ?
        expand_paths<TResult>(std::forward<PathsProvider>(paths),   offset, joinType, miterLimit) :
        shrink_paths<TResult>(std::forward<PathsProvider>(paths), - offset, joinType, miterLimit);
}

Slic3r::Polygons offset(const Slic3r::Polygon &polygon, const double delta, ClipperLib::JoinType joinType, double miterLimit)
    { return to_polygons(raw_offset(ClipperUtils::SinglePathProvider(polygon.points), delta, joinType, miterLimit)); }
Slic3r::ExPolygons offset_ex(const Slic3r::Polygon &polygon, const double delta, ClipperLib::JoinType joinType, double miterLimit)
    { return PolyTreeToExPolygons(offset_paths<ClipperLib::PolyTree>(ClipperUtils::SinglePathProvider(polygon.points), delta, joinType, miterLimit)); }

Slic3r::Polygons offset(const Slic3r::Polygons &polygons, const double delta, ClipperLib::JoinType joinType, double miterLimit)
    { return to_polygons(offset_paths<ClipperLib::Paths>(ClipperUtils::PolygonsProvider(polygons), delta, joinType, miterLimit)); }
Slic3r::ExPolygons offset_ex(const Slic3r::Polygons &polygons, const double delta, ClipperLib::JoinType joinType, double miterLimit)
    { return PolyTreeToExPolygons(offset_paths<ClipperLib::PolyTree>(ClipperUtils::PolygonsProvider(polygons), delta, joinType, miterLimit)); }

Slic3r::Polygons offset(const Slic3r::Polyline &polyline, const double delta, ClipperLib::JoinType joinType, double miterLimit, ClipperLib::EndType end_type)
    { assert(delta > 0); return to_polygons(clipper_union<ClipperLib::Paths>(raw_offset_polyline(ClipperUtils::SinglePathProvider(polyline.points), delta, joinType, miterLimit, end_type))); }
Slic3r::Polygons offset(const Slic3r::Polylines &polylines, const double delta, ClipperLib::JoinType joinType, double miterLimit, ClipperLib::EndType end_type)
    { assert(delta > 0); return to_polygons(clipper_union<ClipperLib::Paths>(raw_offset_polyline(ClipperUtils::PolylinesProvider(polylines), delta, joinType, miterLimit, end_type))); }

Slic3r::ExPolygons offset_ex(const Slic3r::Polyline &polyline, const double delta, ClipperLib::JoinType joinType, double miterLimit, ClipperLib::EndType end_type)
    { assert(delta > 0); return PolyTreeToExPolygons(clipper_union<ClipperLib::PolyTree>(raw_offset_polyline(ClipperUtils::SinglePathProvider(polyline.points), delta, joinType, miterLimit, end_type))); }

Polygons contour_to_polygons(const Polygon &polygon, const float line_width, ClipperLib::JoinType join_type, double miter_limit){
    assert(line_width > 1.f); return to_polygons(clipper_union<ClipperLib::Paths>(
        raw_offset(ClipperUtils::SinglePathProvider(polygon.points), line_width/2, join_type, miter_limit, ClipperLib::etClosedLine)));}
Polygons contour_to_polygons(const Polygons &polygons, const float line_width, ClipperLib::JoinType join_type, double miter_limit){
    assert(line_width > 1.f); return to_polygons(clipper_union<ClipperLib::Paths>(
        raw_offset(ClipperUtils::PolygonsProvider(polygons), line_width/2, join_type, miter_limit, ClipperLib::etClosedLine)));}

// returns number of expolygons collected (0 or 1).
static int offset_expolygon_inner(const Slic3r::ExPolygon &expoly, const double delta, ClipperLib::JoinType joinType, double miterLimit, ClipperLib::Paths &out)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

    // 1) Offset the outer contour.
    ClipperLib::Paths contours;
    {
        ClipperLib::ClipperOffset co;
        if (joinType == jtRound)
            co.ArcTolerance = miterLimit;
        else
            co.MiterLimit = miterLimit;
        co.ShortestEdgeLength = std::abs(delta * ClipperOffsetShortestEdgeFactor);
        co.AddPath(expoly.contour.points, joinType, ClipperLib::etClosedPolygon);
        co.Execute(contours, delta);
    }
    if (contours.empty())
        // No need to try to offset the holes.
        return 0;

    if (expoly.holes.empty()) {
        // No need to subtract holes from the offsetted expolygon, we are done.
        append(out, std::move(contours));
    } else {
        // 2) Offset the holes one by one, collect the offsetted holes.
        ClipperLib::Paths holes;
        {
            for (const Polygon &hole : expoly.holes) {
                ClipperLib::ClipperOffset co;
                if (joinType == jtRound)
                    co.ArcTolerance = miterLimit;
                else
                    co.MiterLimit = miterLimit;
                co.ShortestEdgeLength = std::abs(delta * ClipperOffsetShortestEdgeFactor);
                co.AddPath(hole.points, joinType, ClipperLib::etClosedPolygon);
                ClipperLib::Paths out2;
                // Execute reorients the contours so that the outer most contour has a positive area. Thus the output
                // contours will be CCW oriented even though the input paths are CW oriented.
                // Offset is applied after contour reorientation, thus the signum of the offset value is reversed.
                co.Execute(out2, - delta);
                append(holes, std::move(out2));
            }
        }

        // 3) Subtract holes from the contours.
        if (holes.empty()) {
            // No hole remaining after an offset. Just copy the outer contour.
            append(out, std::move(contours));
        } else if (delta < 0) {
            // Negative offset. There is a chance, that the offsetted hole intersects the outer contour. 
            // Subtract the offsetted holes from the offsetted contours.            
            if (auto output = clipper_do<ClipperLib::Paths>(ClipperLib::ctDifference, contours, holes, ClipperLib::pftNonZero); ! output.empty()) {
                append(out, std::move(output));
            } else {
                // The offsetted holes have eaten up the offsetted outer contour.
                return 0;
            }
        } else {
            // Positive offset. As long as the Clipper offset does what one expects it to do, the offsetted hole will have a smaller
            // area than the original hole or even disappear, therefore there will be no new intersections.
            // Just collect the reversed holes.
            out.reserve(contours.size() + holes.size());
            append(out, std::move(contours));
            // Reverse the holes in place.
            for (size_t i = 0; i < holes.size(); ++ i)
                std::reverse(holes[i].begin(), holes[i].end());
            append(out, std::move(holes));
        }
    }

    return 1;
}

static int offset_expolygon_inner(const Slic3r::Surface &surface, const double delta, ClipperLib::JoinType joinType, double miterLimit, ClipperLib::Paths &out)
    { return offset_expolygon_inner(surface.expolygon, delta, joinType, miterLimit, out); }
static int offset_expolygon_inner(const Slic3r::Surface *surface, const double delta, ClipperLib::JoinType joinType, double miterLimit, ClipperLib::Paths &out)
    { return offset_expolygon_inner(surface->expolygon, delta, joinType, miterLimit, out); }

ClipperLib::Paths expolygon_offset(const Slic3r::ExPolygon &expolygon, const double delta, ClipperLib::JoinType joinType, double miterLimit)
{
    ClipperLib::Paths out;
    offset_expolygon_inner(expolygon, delta, joinType, miterLimit, out);
    return out;
}

// This is a safe variant of the polygons offset, tailored for multiple ExPolygons.
// It is required, that the input expolygons do not overlap and that the holes of each ExPolygon don't intersect with their respective outer contours.
// Each ExPolygon is offsetted separately. For outer offset, the the offsetted ExPolygons shall be united outside of this function.
template<typename ExPolygonVector>
static std::pair<ClipperLib::Paths, size_t> expolygons_offset_raw(const ExPolygonVector &expolygons, const double delta, ClipperLib::JoinType joinType, double miterLimit)
{
    // Offsetted ExPolygons before they are united.
    ClipperLib::Paths output;
    output.reserve(expolygons.size());
    // How many non-empty offsetted expolygons were actually collected into output?
    // If only one, then there is no need to do a final union.
    size_t expolygons_collected = 0;
    for (const auto &expoly : expolygons)
        expolygons_collected += offset_expolygon_inner(expoly, delta, joinType, miterLimit, output);
    return std::make_pair(std::move(output), expolygons_collected);
}

// See comment on expolygon_offsets_raw. In addition, for positive offset the contours are united.
template<typename ExPolygonVector>
static ClipperLib::Paths expolygons_offset(const ExPolygonVector &expolygons, const double delta, ClipperLib::JoinType joinType, double miterLimit)
{
    auto [output, expolygons_collected] = expolygons_offset_raw(expolygons, delta, joinType, miterLimit);
    // Unite the offsetted expolygons.
    return expolygons_collected > 1 && delta > 0 ?
        // There is a chance that the outwards offsetted expolygons may intersect. Perform a union.
        clipper_union<ClipperLib::Paths>(output) :
        // Negative offset. The shrunk expolygons shall not mutually intersect. Just copy the output.
        output;
}

// See comment on expolygons_offset_raw. In addition, the polygons are always united to conver to polytree.
template<typename ExPolygonVector>
static ClipperLib::PolyTree expolygons_offset_pt(const ExPolygonVector &expolygons, const double delta, ClipperLib::JoinType joinType, double miterLimit)
{
    auto [output, expolygons_collected] = expolygons_offset_raw(expolygons, delta, joinType, miterLimit);
    // Unite the offsetted expolygons for both the 
    return clipper_union<ClipperLib::PolyTree>(output);
}

Slic3r::Polygons offset(const Slic3r::ExPolygon &expolygon, const double delta, ClipperLib::JoinType joinType, double miterLimit)
    { return to_polygons(expolygon_offset(expolygon, delta, joinType, miterLimit)); }
Slic3r::Polygons offset(const Slic3r::ExPolygons &expolygons, const double delta, ClipperLib::JoinType joinType, double miterLimit)
    { return to_polygons(expolygons_offset(expolygons, delta, joinType, miterLimit)); }
Slic3r::Polygons offset(const Slic3r::Surfaces &surfaces, const double delta, ClipperLib::JoinType joinType, double miterLimit)
    { return to_polygons(expolygons_offset(surfaces, delta, joinType, miterLimit)); }
Slic3r::Polygons offset(const Slic3r::SurfacesPtr &surfaces, const double delta, ClipperLib::JoinType joinType, double miterLimit)
    { return to_polygons(expolygons_offset(surfaces, delta, joinType, miterLimit)); }
Slic3r::ExPolygons offset_ex(const Slic3r::ExPolygon &expolygon, const double delta, ClipperLib::JoinType joinType, double miterLimit)
    //FIXME one may spare one Clipper Union call.
    { return ClipperPaths_to_Slic3rExPolygons(expolygon_offset(expolygon, delta, joinType, miterLimit), /* do union */ false); }
Slic3r::ExPolygons offset_ex(const Slic3r::ExPolygons &expolygons, const double delta, ClipperLib::JoinType joinType, double miterLimit)
    { return PolyTreeToExPolygons(expolygons_offset_pt(expolygons, delta, joinType, miterLimit)); }
Slic3r::ExPolygons offset_ex(const Slic3r::Surfaces &surfaces, const double delta, ClipperLib::JoinType joinType, double miterLimit)
    { return PolyTreeToExPolygons(expolygons_offset_pt(surfaces, delta, joinType, miterLimit)); }
Slic3r::ExPolygons offset_ex(const Slic3r::SurfacesPtr &surfaces, const double delta, ClipperLib::JoinType joinType, double miterLimit)
    { return PolyTreeToExPolygons(expolygons_offset_pt(surfaces, delta, joinType, miterLimit)); }

Polygons offset2(const ExPolygons &expolygons, const double delta1, const double delta2, ClipperLib::JoinType joinType, double miterLimit)
{
    return to_polygons(offset_paths<ClipperLib::Paths>(expolygons_offset(expolygons, delta1, joinType, miterLimit), delta2, joinType, miterLimit));
}
ExPolygons offset2_ex(const ExPolygons &expolygons, const double delta1, const double delta2, ClipperLib::JoinType joinType, double miterLimit)
{
    return PolyTreeToExPolygons(offset_paths<ClipperLib::PolyTree>(expolygons_offset(expolygons, delta1, joinType, miterLimit), delta2, joinType, miterLimit));
}
ExPolygons offset2_ex(const Surfaces &surfaces, const double delta1, const double delta2, ClipperLib::JoinType joinType, double miterLimit)
{
    //FIXME it may be more efficient to offset to_expolygons(surfaces) instead of to_polygons(surfaces).
    return PolyTreeToExPolygons(offset_paths<ClipperLib::PolyTree>(expolygons_offset(surfaces, delta1, joinType, miterLimit), delta2, joinType, miterLimit));
}

// Offset outside, then inside produces morphological closing. All deltas should be positive.
Slic3r::Polygons closing(const Slic3r::Polygons &polygons, const double delta1, const double delta2, ClipperLib::JoinType joinType, double miterLimit)
{
    assert(delta1 > 0);
    assert(delta2 > 0);
    return to_polygons(shrink_paths<ClipperLib::Paths>(expand_paths<ClipperLib::Paths>(ClipperUtils::PolygonsProvider(polygons), delta1, joinType, miterLimit), delta2, joinType, miterLimit));
}
Slic3r::ExPolygons closing_ex(const Slic3r::Polygons &polygons, const double delta1, const double delta2, ClipperLib::JoinType joinType, double miterLimit)
{
    assert(delta1 > 0);
    assert(delta2 > 0);
    return PolyTreeToExPolygons(shrink_paths<ClipperLib::PolyTree>(expand_paths<ClipperLib::Paths>(ClipperUtils::PolygonsProvider(polygons), delta1, joinType, miterLimit), delta2, joinType, miterLimit));
}
Slic3r::ExPolygons closing_ex(const Slic3r::Surfaces &surfaces, const double delta1, const double delta2, ClipperLib::JoinType joinType, double miterLimit)
{
    assert(delta1 > 0);
    assert(delta2 > 0);
    //FIXME it may be more efficient to offset to_expolygons(surfaces) instead of to_polygons(surfaces).
    return PolyTreeToExPolygons(shrink_paths<ClipperLib::PolyTree>(expand_paths<ClipperLib::Paths>(ClipperUtils::SurfacesProvider(surfaces), delta1, joinType, miterLimit), delta2, joinType, miterLimit));
}

// Offset inside, then outside produces morphological opening. All deltas should be positive.
Slic3r::Polygons opening(const Slic3r::Polygons &polygons, const double delta1, const double delta2, ClipperLib::JoinType joinType, double miterLimit)
{
    assert(delta1 > 0);
    assert(delta2 > 0);
    return to_polygons(expand_paths<ClipperLib::Paths>(shrink_paths<ClipperLib::Paths>(ClipperUtils::PolygonsProvider(polygons), delta1, joinType, miterLimit), delta2, joinType, miterLimit));
}
Slic3r::Polygons opening(const Slic3r::ExPolygons &expolygons, const double delta1, const double delta2, ClipperLib::JoinType joinType, double miterLimit)
{
    assert(delta1 > 0);
    assert(delta2 > 0);
    return to_polygons(expand_paths<ClipperLib::Paths>(shrink_paths<ClipperLib::Paths>(ClipperUtils::ExPolygonsProvider(expolygons), delta1, joinType, miterLimit), delta2, joinType, miterLimit));
}
Slic3r::Polygons opening(const Slic3r::Surfaces &surfaces, const double delta1, const double delta2, ClipperLib::JoinType joinType, double miterLimit)
{
    assert(delta1 > 0);
    assert(delta2 > 0);
    //FIXME it may be more efficient to offset to_expolygons(surfaces) instead of to_polygons(surfaces).
    return to_polygons(expand_paths<ClipperLib::Paths>(shrink_paths<ClipperLib::Paths>(ClipperUtils::SurfacesProvider(surfaces), delta1, joinType, miterLimit), delta2, joinType, miterLimit));
}
Slic3r::ExPolygons opening_ex(const Slic3r::Polygons& polygons, const double delta1, const double delta2, ClipperLib::JoinType joinType, double miterLimit)
{
    assert(delta1 > 0);
    assert(delta2 > 0);
    return PolyTreeToExPolygons(expand_paths<ClipperLib::PolyTree>(shrink_paths<ClipperLib::Paths>(ClipperUtils::PolygonsProvider(polygons), delta1, joinType, miterLimit), delta2, joinType, miterLimit));
}

bool test_path(const ClipperLib::Path &path) {

    double area = ClipperLib::Area(path);
    // get highest dist, but as it's n² in complexity, i use 2*dist to center wich is 2n in complexity
    ClipperLib::cInt max_dist_sqr= 0;
    // Centroid need the signed area.
    ClipperLib::IntPoint centroid = ClipperLib::Centroid(path, area);
    area = std::abs(area);
    for (const ClipperLib::IntPoint& pt : path) {
        // &0x3FFFFFFF to let  (dx * dx + dy * dy) be storable into a int64
        ClipperLib::cInt dx = std::abs(pt.x() - centroid.x()) & 0x3FFFFFFF;
        ClipperLib::cInt dy = std::abs(pt.y() - centroid.y()) & 0x3FFFFFFF;
        ClipperLib::cInt dist_sqr = (dx * dx + dy * dy);
        // store a bit more than the max (up to x2), but good enough as it avoid a branch.
        max_dist_sqr = max_dist_sqr | dist_sqr; //std::max(max_dist_sqrd, dist_sqrd);
    }
    // max_dist is the "biggest radius"
    // area is < 2*max_dist * 2*max_dist
    // here we create the min area posible: a cube with the radius x 2*Epsilon
    // if it's lower than that, it means that the polygon is too small or too narrow.
    return (area < (2 * SCALED_EPSILON) * std::sqrt(max_dist_sqr));
}

void remove_small_areas(ClipperLib::Paths& paths) {
    for (int idx_path = 0; idx_path < paths.size(); ++idx_path) {
        if (test_path(paths[idx_path])) {
            paths.erase(paths.begin() + idx_path);
            --idx_path;
        }
    }
}

void remove_small_areas(ClipperLib::PolyTree& tree) {
    for (int idx_poly = 0; idx_poly < tree.ChildCount(); ++idx_poly) {
        ClipperLib::PolyNode* ex_polygon = tree.Childs[idx_poly];
        if (test_path(ex_polygon->Contour)) {
            tree.Childs.erase(tree.Childs.begin() + idx_poly);
            --idx_poly;
        } else {
            for (int i = 0; i < ex_polygon->ChildCount(); ++i)
            {
                if (test_path(ex_polygon->Childs[i]->Contour)) {
                    ex_polygon->Childs.erase(ex_polygon->Childs.begin() + i);
                    --i;
                }
            }
        }
    }
}

// Fix of #117: A large fractal pyramid takes ages to slice
// The Clipper library has difficulties processing overlapping polygons.
// Namely, the function ClipperLib::JoinCommonEdges() has potentially a terrible time complexity if the output
// of the operation is of the PolyTree type.
// This function implemenets a following workaround:
// 1) Peform the Clipper operation with the output to Paths. This method handles overlaps in a reasonable time.
// 2) Run Clipper Union once again to extract the PolyTree from the result of 1).
template<typename PathProvider1, typename PathProvider2>
inline ClipperLib::PolyTree clipper_do_polytree(
    const ClipperLib::ClipType       clipType,
    PathProvider1                  &&subject,
    PathProvider2                  &&clip,
    const ClipperLib::PolyFillType   fillType)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

    // Perform the operation with the output to input_subject.
    // This pass does not generate a PolyTree, which is a very expensive operation with the current Clipper library
    // if there are overapping edges.
    if (auto output = clipper_do<ClipperLib::Paths>(clipType, subject, clip, fillType); ! output.empty()) {
        // remove too small polygons & holes
        remove_small_areas(output);

        // Perform an additional Union operation to generate the PolyTree ordering.
        return clipper_union<ClipperLib::PolyTree>(output, fillType);
    }
    return ClipperLib::PolyTree();
}

template<typename PathProvider1, typename PathProvider2>
inline ClipperLib::PolyTree clipper_do_polytree(
    const ClipperLib::ClipType       clipType,
    PathProvider1                  &&subject,
    PathProvider2                  &&clip,
    const ClipperLib::PolyFillType   fillType,
    const ApplySafetyOffset          do_safety_offset)
{
    assert(do_safety_offset == ApplySafetyOffset::No || clipType != ClipperLib::ctUnion);

    if (do_safety_offset == ApplySafetyOffset::Yes) {
        ClipperLib::PolyTree retval = clipper_do_polytree(clipType, std::forward<PathProvider1>(subject), safety_offset(std::forward<PathProvider2>(clip)), fillType);
        // if safety_offset_, remove too small polygons & holes
        for (int idx_poly = 0; idx_poly < retval.ChildCount(); ++idx_poly) {
            ClipperLib::PolyNode* ex_polygon = retval.Childs[idx_poly];
            if (test_path(ex_polygon->Contour)) {
                retval.Childs.erase(retval.Childs.begin() + idx_poly);
                --idx_poly;
            } else {
                for (int i = 0; i < ex_polygon->ChildCount(); ++i)
                {
                    if (test_path(ex_polygon->Childs[i]->Contour)) {
                        ex_polygon->Childs.erase(ex_polygon->Childs.begin() + i);
                        --i;
                    }
                }
            }
        }
        return retval;
    } else {
        return clipper_do_polytree(clipType, std::forward<PathProvider1>(subject), std::forward<PathProvider2>(clip), fillType);
    }
}

template<class TSubj, class TClip>
static inline Polygons _clipper(ClipperLib::ClipType clipType, TSubj &&subject, TClip &&clip, ApplySafetyOffset do_safety_offset)
{
    return to_polygons(clipper_do<ClipperLib::Paths>(clipType, std::forward<TSubj>(subject), std::forward<TClip>(clip), ClipperLib::pftNonZero, do_safety_offset));
}

Slic3r::Polygons diff(const Slic3r::Polygon &subject, const Slic3r::Polygon &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctDifference, ClipperUtils::SinglePathProvider(subject.points), ClipperUtils::SinglePathProvider(clip.points), do_safety_offset); }
Slic3r::Polygons diff(const Slic3r::Polygons &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctDifference, ClipperUtils::PolygonsProvider(subject), ClipperUtils::PolygonsProvider(clip), do_safety_offset); }
Slic3r::Polygons diff_clipped(const Slic3r::Polygons &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset) 
    { return diff(subject, ClipperUtils::clip_clipper_polygons_with_subject_bbox(clip, get_extents(subject).inflated(SCALED_EPSILON)), do_safety_offset); }
Slic3r::Polygons diff(const Slic3r::Polygons &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctDifference, ClipperUtils::PolygonsProvider(subject), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }
Slic3r::Polygons diff(const Slic3r::ExPolygons &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctDifference, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::PolygonsProvider(clip), do_safety_offset); }
Slic3r::Polygons diff(const Slic3r::ExPolygons &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctDifference, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }
Slic3r::Polygons diff(const Slic3r::Surfaces &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctDifference, ClipperUtils::SurfacesProvider(subject), ClipperUtils::PolygonsProvider(clip), do_safety_offset); }

Slic3r::Polygons intersection(const Slic3r::Polygon &subject, const Slic3r::Polygon &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctIntersection, ClipperUtils::SinglePathProvider(subject.points), ClipperUtils::SinglePathProvider(clip.points), do_safety_offset); }
Slic3r::Polygons intersection(const Slic3r::Polygon &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctIntersection, ClipperUtils::SinglePathProvider(subject.points), ClipperUtils::PolygonsProvider(clip), do_safety_offset); }
Slic3r::Polygons intersection(const Slic3r::Polygons &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctIntersection, ClipperUtils::PolygonsProvider(subject), ClipperUtils::PolygonsProvider(clip), do_safety_offset); }
Slic3r::Polygons intersection_clipped(const Slic3r::Polygons &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset) 
    { return intersection(subject, ClipperUtils::clip_clipper_polygons_with_subject_bbox(clip, get_extents(subject).inflated(SCALED_EPSILON)), do_safety_offset); }
Slic3r::Polygons intersection(const Slic3r::Polygons &subject, const Slic3r::ExPolygon &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctIntersection, ClipperUtils::PolygonsProvider(subject), ClipperUtils::ExPolygonProvider(clip), do_safety_offset); }
Slic3r::Polygons intersection(const Slic3r::Polygon &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctIntersection, ClipperUtils::SinglePathProvider(subject.points), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }
Slic3r::Polygons intersection(const Slic3r::Polygons &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctIntersection, ClipperUtils::PolygonsProvider(subject), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }
Slic3r::Polygons intersection(const Slic3r::ExPolygon &subject, const Slic3r::ExPolygon &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctIntersection, ClipperUtils::ExPolygonProvider(subject), ClipperUtils::ExPolygonProvider(clip), do_safety_offset); }
Slic3r::Polygons intersection(const Slic3r::ExPolygons &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctIntersection, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::PolygonsProvider(clip), do_safety_offset); }
Slic3r::Polygons intersection(const Slic3r::ExPolygons &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctIntersection, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }
Slic3r::Polygons intersection(const Slic3r::Surfaces &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctIntersection, ClipperUtils::SurfacesProvider(subject), ClipperUtils::PolygonsProvider(clip), do_safety_offset); }
Slic3r::Polygons intersection(const Slic3r::Surfaces &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper(ClipperLib::ctIntersection, ClipperUtils::SurfacesProvider(subject), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }
Slic3r::Polygons union_(const Slic3r::Polygons &subject)
    { return _clipper(ClipperLib::ctUnion, ClipperUtils::PolygonsProvider(subject), ClipperUtils::EmptyPathsProvider(), ApplySafetyOffset::No); }
Slic3r::Polygons union_(const Slic3r::Polygons &subject, const ClipperLib::PolyFillType fillType)
    { return to_polygons(clipper_do<ClipperLib::Paths>(ClipperLib::ctUnion, ClipperUtils::PolygonsProvider(subject), ClipperUtils::EmptyPathsProvider(), fillType, ApplySafetyOffset::No)); }
Slic3r::Polygons union_(const Slic3r::ExPolygons &subject)
    { return _clipper(ClipperLib::ctUnion, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::EmptyPathsProvider(), ApplySafetyOffset::No); }
Slic3r::Polygons union_(const Slic3r::Polygons &subject, const Slic3r::Polygons &subject2)
    { return _clipper(ClipperLib::ctUnion, ClipperUtils::PolygonsProvider(subject), ClipperUtils::PolygonsProvider(subject2), ApplySafetyOffset::No); }
Slic3r::Polygons union_(const Slic3r::ExPolygons &subject, const Slic3r::ExPolygons &subject2)
    { return _clipper(ClipperLib::ctUnion, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::ExPolygonsProvider(subject2), ApplySafetyOffset::No); }
Slic3r::Polygons union_(const Slic3r::Polygons &subject, const Slic3r::ExPolygons &subject2)
    { return _clipper(ClipperLib::ctUnion, ClipperUtils::PolygonsProvider(subject), ClipperUtils::ExPolygonsProvider(subject2), ApplySafetyOffset::No); }
Slic3r::Polygons union_(Slic3r::Polygons &&subject, const Slic3r::Polygons &subject2) { 
    if (subject.empty())
        return subject2;
    if (subject2.empty())
        return std::move(subject);
    return union_(subject, subject2);
}
Slic3r::Polygons union_(const Slic3r::Polygons &subject, const Slic3r::ExPolygon &subject2)
    { return _clipper(ClipperLib::ctUnion, ClipperUtils::PolygonsProvider(subject), ClipperUtils::ExPolygonProvider(subject2), ApplySafetyOffset::No); }

template <typename TSubject, typename TClip>
static ExPolygons _clipper_ex(ClipperLib::ClipType clipType, TSubject &&subject,  TClip &&clip, ApplySafetyOffset do_safety_offset, ClipperLib::PolyFillType fill_type = ClipperLib::pftNonZero)
    { return PolyTreeToExPolygons(clipper_do_polytree(clipType, std::forward<TSubject>(subject), std::forward<TClip>(clip), fill_type, do_safety_offset)); }

Slic3r::ExPolygons diff_ex(const Slic3r::Polygon &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::SinglePathProvider(subject.points), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons diff_ex(const Slic3r::Polygons &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::PolygonsProvider(subject), ClipperUtils::PolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons diff_ex(const Slic3r::Polygons &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::PolygonsProvider(subject), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons diff_ex(const Slic3r::Polygons &subject, const Slic3r::Surfaces &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::PolygonsProvider(subject), ClipperUtils::SurfacesProvider(clip), do_safety_offset); }
Slic3r::ExPolygons diff_ex(const Slic3r::ExPolygon &subject, const Slic3r::Polygon &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::ExPolygonProvider(subject), ClipperUtils::SinglePathProvider(clip.points), do_safety_offset); }
Slic3r::ExPolygons diff_ex(const Slic3r::ExPolygon &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::ExPolygonProvider(subject), ClipperUtils::PolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons diff_ex(const Slic3r::ExPolygon &subject, const Slic3r::ExPolygon &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::ExPolygonProvider(subject), ClipperUtils::ExPolygonProvider(clip), do_safety_offset); }
Slic3r::ExPolygons diff_ex(const Slic3r::ExPolygon &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::ExPolygonProvider(subject), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons diff_ex(const Slic3r::ExPolygons &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::PolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons diff_ex(const Slic3r::ExPolygons &subject, const Slic3r::ExPolygon &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::ExPolygonProvider(clip), do_safety_offset); }
Slic3r::ExPolygons diff_ex(const Slic3r::ExPolygons &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons diff_ex(const Slic3r::ExPolygons &subject, const Slic3r::Surfaces &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::SurfacesProvider(clip), do_safety_offset); }
Slic3r::ExPolygons diff_ex(const Slic3r::Surfaces &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::SurfacesProvider(subject), ClipperUtils::PolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons diff_ex(const Slic3r::Surfaces &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::SurfacesProvider(subject), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons diff_ex(const Slic3r::Surfaces &subject, const Slic3r::Surfaces &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::SurfacesProvider(subject), ClipperUtils::SurfacesProvider(clip), do_safety_offset); }
Slic3r::ExPolygons diff_ex(const Slic3r::SurfacesPtr &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::SurfacesPtrProvider(subject), ClipperUtils::PolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons diff_ex(const Slic3r::SurfacesPtr &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctDifference, ClipperUtils::SurfacesPtrProvider(subject), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }

// Same passes as clipper_do_polytree(): the operation, the removal of small areas, then a union that
// builds the hierarchy. Both Clipper instances keep their output vertices, however close.
static Slic3r::ExPolygons clipper_ex_without_cleanup(ClipperLib::ClipType clip_type, const Slic3r::ExPolygons &subject,
    const Slic3r::Polygons &clip)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);
    ClipperLib::Paths output;
    {
        ClipperLib::Clipper clipper;
        clipper.CleanDistance(0.);
        clipper.AddPaths(ClipperUtils::ExPolygonsProvider(subject), ClipperLib::ptSubject, true);
        clipper.AddPaths(ClipperUtils::PolygonsProvider(clip), ClipperLib::ptClip, true);
        clipper.Execute(clip_type, output, ClipperLib::pftNonZero, ClipperLib::pftNonZero);
    }
    if (output.empty())
        return {};
    remove_small_areas(output);
    ClipperLib::Clipper clipper;
    clipper.CleanDistance(0.);
    clipper.AddPaths(output, ClipperLib::ptSubject, true);
    ClipperLib::PolyTree polytree;
    clipper.Execute(ClipperLib::ctUnion, polytree, ClipperLib::pftNonZero, ClipperLib::pftNonZero);
    return PolyTreeToExPolygons(std::move(polytree));
}
Slic3r::ExPolygons diff_ex_without_cleanup(const Slic3r::ExPolygons &subject, const Slic3r::Polygons &clip)
    { return clipper_ex_without_cleanup(ClipperLib::ctDifference, subject, clip); }
Slic3r::ExPolygons union_ex_without_cleanup(const Slic3r::ExPolygons &subject, const Slic3r::Polygons &subject2)
    { return clipper_ex_without_cleanup(ClipperLib::ctUnion, subject, subject2); }

Slic3r::ExPolygons intersection_ex(const Slic3r::Polygons &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctIntersection, ClipperUtils::PolygonsProvider(subject), ClipperUtils::PolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons intersection_ex(const Slic3r::Polygons &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctIntersection, ClipperUtils::PolygonsProvider(subject), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons intersection_ex(const Slic3r::ExPolygon &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctIntersection, ClipperUtils::ExPolygonProvider(subject), ClipperUtils::PolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons intersection_ex(const Slic3r::ExPolygon &subject, const Slic3r::ExPolygon &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctIntersection, ClipperUtils::ExPolygonProvider(subject), ClipperUtils::ExPolygonProvider(clip), do_safety_offset); }
Slic3r::ExPolygons intersection_ex(const Slic3r::ExPolygon &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctIntersection, ClipperUtils::ExPolygonProvider(subject), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons intersection_ex(const Slic3r::ExPolygons &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctIntersection, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::PolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons intersection_ex(const Slic3r::ExPolygons &subject, const Slic3r::ExPolygon &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctIntersection, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::ExPolygonProvider(clip), do_safety_offset); }
Slic3r::ExPolygons intersection_ex(const Slic3r::ExPolygons &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctIntersection, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons intersection_ex(const Slic3r::Surfaces &subject, const Slic3r::Polygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctIntersection, ClipperUtils::SurfacesProvider(subject), ClipperUtils::PolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons intersection_ex(const Slic3r::Surfaces &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctIntersection, ClipperUtils::SurfacesProvider(subject), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }
Slic3r::ExPolygons intersection_ex(const Slic3r::Surfaces &subject, const Slic3r::Surfaces &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctIntersection, ClipperUtils::SurfacesProvider(subject), ClipperUtils::SurfacesProvider(clip), do_safety_offset); }
Slic3r::ExPolygons intersection_ex(const Slic3r::SurfacesPtr &subject, const Slic3r::ExPolygons &clip, ApplySafetyOffset do_safety_offset)
    { return _clipper_ex(ClipperLib::ctIntersection, ClipperUtils::SurfacesPtrProvider(subject), ClipperUtils::ExPolygonsProvider(clip), do_safety_offset); }
// May be used to "heal" unusual models (3DLabPrints etc.) by providing fill_type (pftEvenOdd, pftNonZero, pftPositive, pftNegative).
Slic3r::ExPolygons union_ex(const Slic3r::Polygons &subject, ClipperLib::PolyFillType fill_type)
    { return _clipper_ex(ClipperLib::ctUnion, ClipperUtils::PolygonsProvider(subject), ClipperUtils::EmptyPathsProvider(), ApplySafetyOffset::No, fill_type); }
Slic3r::ExPolygons union_ex(const Slic3r::Polygons &subject, const Slic3r::Polygons &subject2, ClipperLib::PolyFillType fill_type)
    { return _clipper_ex(ClipperLib::ctUnion, ClipperUtils::PolygonsProvider(subject), ClipperUtils::PolygonsProvider(subject2), ApplySafetyOffset::No, fill_type); }
Slic3r::ExPolygons union_ex(const Slic3r::ExPolygons &subject)
    { return PolyTreeToExPolygons(clipper_do_polytree(ClipperLib::ctUnion, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::EmptyPathsProvider(), ClipperLib::pftNonZero)); }
Slic3r::ExPolygons union_ex(const Slic3r::ExPolygons &subject, const Slic3r::ExPolygon &subject2)
    { return PolyTreeToExPolygons(clipper_do_polytree(ClipperLib::ctUnion, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::ExPolygonProvider(subject2), ClipperLib::pftNonZero)); }
Slic3r::ExPolygons union_ex(const Slic3r::ExPolygons &subject, const Slic3r::ExPolygons &subject2)
    { return PolyTreeToExPolygons(clipper_do_polytree(ClipperLib::ctUnion, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::ExPolygonsProvider(subject2), ClipperLib::pftNonZero)); }
Slic3r::ExPolygons union_ex(const Slic3r::Polygons &subject, const Slic3r::ExPolygons &subject2)
    { return PolyTreeToExPolygons(clipper_do_polytree(ClipperLib::ctUnion, ClipperUtils::PolygonsProvider(subject), ClipperUtils::ExPolygonsProvider(subject2), ClipperLib::pftNonZero)); }
Slic3r::ExPolygons union_ex(const Slic3r::ExPolygons &subject, const Slic3r::Polygons &subject2)
    { return PolyTreeToExPolygons(clipper_do_polytree(ClipperLib::ctUnion, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::PolygonsProvider(subject2), ClipperLib::pftNonZero)); }
Slic3r::ExPolygons union_ex(const Slic3r::Surfaces &subject)
    { return PolyTreeToExPolygons(clipper_do_polytree(ClipperLib::ctUnion, ClipperUtils::SurfacesProvider(subject), ClipperUtils::EmptyPathsProvider(), ClipperLib::pftNonZero)); }
Slic3r::ExPolygons union_ex(const Slic3r::ExPolygons & expolygons1, const Slic3r::ExPolygons & expolygons2, ApplySafetyOffset do_safety_offset)
{
    ExPolygons poly_union = expolygons1;
    poly_union.insert(poly_union.end(), expolygons2.begin(), expolygons2.end());
    if(ApplySafetyOffset::Yes == do_safety_offset)
        return union_safety_offset_ex(poly_union);
    else
        return union_ex(poly_union);
    //return _clipper_ex(ClipperLib::ctUnion, poly_union, Slic3r::Polygons(), safety_offset_);
    //OR that, i don't know what is the best
    //return _clipper_ex(ClipperLib::ctUnion, to_polygons(subject1), to_polygons(subject2), safety_offset_);
}

#define CLIPPER_OFFSET_POWER_OF_2 17
#define CLIPPER_OFFSET_SCALE (1 << CLIPPER_OFFSET_POWER_OF_2)
#define CLIPPER_OFFSET_SCALE_ROUNDING_DELTA ((1 << (CLIPPER_OFFSET_POWER_OF_2 - 1)) - 1)
void scaleClipperPolygons(ClipperLib::Paths& polygons)
{
    for (ClipperLib::Paths::iterator it = polygons.begin(); it != polygons.end(); ++it)
        for (ClipperLib::Path::iterator pit = (*it).begin(); pit != (*it).end(); ++pit) {
            pit->x() <<= CLIPPER_OFFSET_POWER_OF_2;
            pit->y() <<= CLIPPER_OFFSET_POWER_OF_2;
        }
}
// Polylines are clipped on coordinates scaled by CLIPPER_OFFSET_SCALE and slightly shifted ("xy safing"),
// a workaround for a Clipper bug that may pick the wrong point on equal Y coordinates.
// _clipper_pl_open_prepare() converts the open subject and the closed clip once;
// _clipper_pl_open_execute() then runs one operation on a fresh clipper and restores the slicer
// coordinates. Operations run on the same prepared input share the same cut points. (A Clipper
// object cannot run a second operation on open paths: its open edges are not reset between runs.)
// With a single subject path, _clipper_pl_open_execute() sorts and orients pieces along the
// subject and glues cuts thinner than SCALED_EPSILON. A closed subject retains its repeated start:
// departure is at zero arc length, arrival is at the total length (see _place_subject_piece()).
// The path may be a polyline or one polygon opened by _clipper_pl_closed(); multiple subject paths
// are not oriented by this processing.

struct PreparedPolylineClip
{
    ClipperLib::Paths subject;
    ClipperLib::Paths clip;
    // The single subject path in slicer coordinates (polyline or opened polygon), empty otherwise.
    Points single_subject;
};

/*
Segments of one subject path, prepared once for all the pieces cut from it.

Each piece end and each first-segment midpoint is located on the subject segment closest to it.
A scan of every segment, for every piece, costs pieces x segments. This class keeps the arc length
at each subject point and, for long subjects, a uniform grid of the cells covered by each segment
bounding box. A search collects the segments of the cells around the point, ring by ring, until
every segment left outside the collected square is provably farther than the closest one found.
It then evaluates the collected segments in index order with the expressions of the full scan, so
it returns exactly the scan result, ties included (the first segment at the minimal distance).
Short subjects, and subjects whose long segments would cover too many cells, are scanned in full.
The subject is borrowed and must outlive the index; the search buffers make one index usable by
one thread at a time.
*/
class SubjectSegments
{
public:
    explicit SubjectSegments(const Points &subject);
    const Points &points() const { return m_subject; }
    // Total arc length of the subject.
    double length() const;
    // Arc length, from the start of the subject, of the subject point closest to point.
    double position(const Vec2d &point) const;
    // Vector of the closest segment of nonzero length to point, or zero when there is none.
    Vec2d closest_direction(const Vec2d &point) const;

private:
    // Squared distance from point to segment idx (joining subject[idx - 1] and subject[idx]),
    // with the projection parameter t, evaluated exactly like the original full scans.
    double distance_sqr(size_t idx, const Vec2d &point, double &t) const;
    // With the grid: segment indices, in increasing order, that include every segment at the
    // minimal distance from point; segments of zero length are left out when skip_degenerate is set.
    const std::vector<size_t> &candidates(const Vec2d &point, bool skip_degenerate) const;

    const Points &m_subject;
    // With the grid: arc length at each subject point, accumulated in order like the original scans.
    std::vector<double> m_lengths;
    // Uniform grid, stored as compressed rows: the segments of cell c are
    // m_cell_segments[m_cell_start[c] .. m_cell_start[c + 1]).
    bool m_has_grid = false;
    double m_min_x = 0., m_min_y = 0., m_cell = 1.;
    size_t m_columns = 0, m_rows = 0;
    std::vector<size_t> m_cell_start;
    std::vector<size_t> m_cell_segments;
    // Search buffers: the last search that collected each segment, and the collected indices.
    mutable std::vector<size_t> m_seen;
    mutable size_t m_search = 0;
    mutable std::vector<size_t> m_found;
};

SubjectSegments::SubjectSegments(const Points &subject) : m_subject(subject)
{
    // A grid only pays off for long subjects; about one segment per cell. Without a grid, the
    // searches are the original scans and nothing is allocated here.
    if (subject.size() < 65)
        return;
    const size_t segments = subject.size() - 1;
    const BoundingBox box(subject);
    const double width = double(box.max.x() - box.min.x()) + 1.;
    const double height = double(box.max.y() - box.min.y()) + 1.;
    // The second bound limits each side to 2 x segments cells for very thin subjects.
    m_cell = std::max({std::sqrt(width * height / double(segments)), std::max(width, height) / double(2 * segments), 1.});
    m_min_x = double(box.min.x());
    m_min_y = double(box.min.y());
    m_columns = size_t(width / m_cell) + 1;
    m_rows = size_t(height / m_cell) + 1;
    const auto cell_x = [this](double x) { return std::min(m_columns - 1, size_t(std::max(0., std::floor((x - m_min_x) / m_cell)))); };
    const auto cell_y = [this](double y) { return std::min(m_rows - 1, size_t(std::max(0., std::floor((y - m_min_y) / m_cell)))); };
    // Count the cells of every segment box; long segments covering many cells disable the grid.
    std::vector<size_t> counts(m_columns * m_rows + 1, 0);
    size_t total = 0;
    for (size_t idx = 1; idx < subject.size(); ++idx) {
        const Point &a = subject[idx - 1], &b = subject[idx];
        const size_t x0 = cell_x(double(std::min(a.x(), b.x()))), x1 = cell_x(double(std::max(a.x(), b.x())));
        const size_t y0 = cell_y(double(std::min(a.y(), b.y()))), y1 = cell_y(double(std::max(a.y(), b.y())));
        total += (x1 - x0 + 1) * (y1 - y0 + 1);
        if (total > 16 * segments)
            return;
        for (size_t y = y0; y <= y1; ++y)
            for (size_t x = x0; x <= x1; ++x)
                ++counts[y * m_columns + x];
    }
    m_cell_start.assign(counts.size(), 0);
    for (size_t cell = 1; cell < counts.size(); ++cell)
        m_cell_start[cell] = m_cell_start[cell - 1] + counts[cell - 1];
    m_cell_segments.assign(total, 0);
    std::vector<size_t> fill(m_cell_start.begin(), m_cell_start.end() - 1);
    for (size_t idx = 1; idx < subject.size(); ++idx) {
        const Point &a = subject[idx - 1], &b = subject[idx];
        const size_t x0 = cell_x(double(std::min(a.x(), b.x()))), x1 = cell_x(double(std::max(a.x(), b.x())));
        const size_t y0 = cell_y(double(std::min(a.y(), b.y()))), y1 = cell_y(double(std::max(a.y(), b.y())));
        for (size_t y = y0; y <= y1; ++y)
            for (size_t x = x0; x <= x1; ++x)
                m_cell_segments[fill[y * m_columns + x]++] = idx;
    }
    m_lengths.assign(subject.size(), 0.);
    for (size_t idx = 1; idx < subject.size(); ++idx) {
        const Vec2d start = subject[idx - 1].cast<double>();
        const Vec2d segment = subject[idx].cast<double>() - start;
        m_lengths[idx] = m_lengths[idx - 1] + std::sqrt(segment.squaredNorm());
    }
    m_seen.assign(subject.size(), 0);
    m_has_grid = true;
}

double SubjectSegments::length() const
{
    if (m_has_grid)
        return m_lengths.back();
    // Accumulated in subject order, like the grid lengths and the original scans.
    double length = 0.;
    for (size_t idx = 1; idx < m_subject.size(); ++idx) {
        const Vec2d start = m_subject[idx - 1].cast<double>();
        const Vec2d segment = m_subject[idx].cast<double>() - start;
        length += std::sqrt(segment.squaredNorm());
    }
    return length;
}

double SubjectSegments::distance_sqr(size_t idx, const Vec2d &point, double &t) const
{
    const Vec2d start = m_subject[idx - 1].cast<double>();
    const Vec2d segment = m_subject[idx].cast<double>() - start;
    const double segment_length_sqr = segment.squaredNorm();
    t = segment_length_sqr > 0. ? std::clamp((point - start).dot(segment) / segment_length_sqr, 0., 1.) : 0.;
    return (start + t * segment - point).squaredNorm();
}

const std::vector<size_t> &SubjectSegments::candidates(const Vec2d &point, bool skip_degenerate) const
{
    assert(m_has_grid);
    m_found.clear();
    ++m_search;
    const long long columns = (long long)m_columns, rows = (long long)m_rows;
    const long long cx = std::clamp((long long)std::floor((point.x() - m_min_x) / m_cell), 0ll, columns - 1);
    const long long cy = std::clamp((long long)std::floor((point.y() - m_min_y) / m_cell), 0ll, rows - 1);
    double best = std::numeric_limits<double>::infinity();
    const auto visit = [&](long long x, long long y) {
        if (x < 0 || y < 0 || x >= columns || y >= rows)
            return;
        const size_t cell = size_t(y * columns + x);
        for (size_t at = m_cell_start[cell]; at < m_cell_start[cell + 1]; ++at) {
            const size_t idx = m_cell_segments[at];
            if (m_seen[idx] == m_search)
                continue;
            m_seen[idx] = m_search;
            const Vec2d start = m_subject[idx - 1].cast<double>();
            if (skip_degenerate && (m_subject[idx].cast<double>() - start).squaredNorm() == 0.)
                continue;
            m_found.push_back(idx);
            double t;
            best = std::min(best, this->distance_sqr(idx, point, t));
        }
    };
    for (long long ring = 0;; ++ring) {
        if (ring == 0)
            visit(cx, cy);
        else
            for (long long d = -ring; d <= ring; ++d) {
                visit(cx + d, cy - ring);
                visit(cx + d, cy + ring);
                if (d != -ring && d != ring) {
                    visit(cx - ring, cy + d);
                    visit(cx + ring, cy + d);
                }
            }
        if (cx - ring <= 0 && cy - ring <= 0 && cx + ring >= columns - 1 && cy + ring >= rows - 1)
            break;
        // Every segment not collected lies outside the square of the visited cells, beyond the
        // grid border on a side that reaches it. The margins absorb the rounding of cell indices
        // and of the evaluated squared distances.
        const double inf = std::numeric_limits<double>::infinity();
        const double gap = std::min({cx - ring <= 0 ? inf : point.x() - (m_min_x + double(cx - ring) * m_cell),
                                     cx + ring >= columns - 1 ? inf : m_min_x + double(cx + ring + 1) * m_cell - point.x(),
                                     cy - ring <= 0 ? inf : point.y() - (m_min_y + double(cy - ring) * m_cell),
                                     cy + ring >= rows - 1 ? inf : m_min_y + double(cy + ring + 1) * m_cell - point.y()}) - 2.;
        if (gap > 0. && best < gap * gap * (1. - 1e-9))
            break;
    }
    std::sort(m_found.begin(), m_found.end());
    return m_found;
}

double SubjectSegments::position(const Vec2d &point) const
{
    double best_distance_sqr = std::numeric_limits<double>::max();
    double best_position = 0.;
    if (!m_has_grid) {
        // The full scan, accumulating the arc length along the subject.
        double length = 0.;
        for (size_t idx = 1; idx < m_subject.size(); ++idx) {
            const Vec2d start = m_subject[idx - 1].cast<double>();
            const Vec2d segment = m_subject[idx].cast<double>() - start;
            const double segment_length_sqr = segment.squaredNorm();
            const double t = segment_length_sqr > 0. ? std::clamp((point - start).dot(segment) / segment_length_sqr, 0., 1.) : 0.;
            const double distance_sqr = (start + t * segment - point).squaredNorm();
            const double segment_length = std::sqrt(segment_length_sqr);
            if (distance_sqr < best_distance_sqr) {
                best_distance_sqr = distance_sqr;
                best_position = length + t * segment_length;
            }
            length += segment_length;
        }
        return best_position;
    }
    for (const size_t idx : this->candidates(point, false)) {
        double t;
        const double distance_sqr = this->distance_sqr(idx, point, t);
        if (distance_sqr < best_distance_sqr) {
            best_distance_sqr = distance_sqr;
            const Vec2d segment = m_subject[idx].cast<double>() - m_subject[idx - 1].cast<double>();
            best_position = m_lengths[idx - 1] + t * std::sqrt(segment.squaredNorm());
        }
    }
    return best_position;
}

Vec2d SubjectSegments::closest_direction(const Vec2d &point) const
{
    double best_distance_sqr = std::numeric_limits<double>::max();
    Vec2d subject_direction = Vec2d::Zero();
    if (!m_has_grid) {
        // The full scan over the segments of nonzero length.
        for (size_t idx = 1; idx < m_subject.size(); ++idx) {
            const Vec2d start = m_subject[idx - 1].cast<double>();
            const Vec2d segment = m_subject[idx].cast<double>() - start;
            const double segment_length_sqr = segment.squaredNorm();
            if (segment_length_sqr == 0.)
                continue;
            const double t = std::clamp((point - start).dot(segment) / segment_length_sqr, 0., 1.);
            const double distance_sqr = (start + t * segment - point).squaredNorm();
            if (distance_sqr < best_distance_sqr) {
                best_distance_sqr = distance_sqr;
                subject_direction = segment;
            }
        }
        return subject_direction;
    }
    for (const size_t idx : this->candidates(point, true)) {
        double t;
        const double distance_sqr = this->distance_sqr(idx, point, t);
        if (distance_sqr < best_distance_sqr) {
            best_distance_sqr = distance_sqr;
            subject_direction = m_subject[idx].cast<double>() - m_subject[idx - 1].cast<double>();
        }
    }
    return subject_direction;
}

// Arc length, from the start of subject, of the subject point closest to pt. Cut points lie on the
// subject up to the rounding of the cut, so this locates each piece end along the subject. A subject
// that passes within a few units of itself may locate such a point on the wrong pass.
// Inputs are borrowed and unchanged; a closed subject's repeated start maps to zero here.
static double _subject_position(const SubjectSegments &subject, const Point &pt)
{
    return subject.position(pt.cast<double>());
}

// Projects the first segment's floating-point midpoint to find its direction along the subject,
// reverses the borrowed piece in place when necessary, and returns ordered arc-length bounds.
// Clipping has removed duplicate adjacent points and one-point pieces; assertions reject violations.
// The subject is borrowed and unchanged. For closed subjects, arrival at the repeated start is the
// total length; nearby passes remain subject to the nearest-projection ambiguity of _subject_position.
static SubjectInterval _place_subject_piece(Polyline &piece, const SubjectSegments &subject)
{
    const Points &points = subject.points();
    assert(piece.size() >= 2 && points.size() >= 2);
    const Vec2d direction = piece.points[1].cast<double>() - piece.front().cast<double>();
    assert(direction.squaredNorm() > 0.);
    const Vec2d midpoint = piece.front().cast<double>() + 0.5 * direction;
    if (direction.dot(subject.closest_direction(midpoint)) < 0.)
        piece.reverse();
    const double start = _subject_position(subject, piece.front());
    double end = _subject_position(subject, piece.back());
    if (points.front() == points.back()) {
        if (piece.back() == points.front() || end < start)
            end = subject.length();
        return {start, end};
    }
    return {std::min(start, end), std::max(start, end)};
}

// Glues back the pieces of one clipped polyline that were cut less than SCALED_EPSILON apart along the
// subject. Each piece is located along the subject by the arc length of its two ends (Clipper may
// reverse open pieces) and each piece is oriented once before sorting. Two consecutive pieces whose gap along
// the subject is shorter than SCALED_EPSILON are concatenated, and the
// second junction point is dropped. Ends that are close in the plane but far apart along the subject
// (a path coming back next to itself, the two ends of a loop) are never glued. The output is sorted
// and oriented along the subject, including closed subjects with arrival at total loop length.
// Pieces are moved into the output, subject is borrowed unchanged, and each glued stretch is appended
// to the optional borrowed gaps output. Nondegenerate pieces are required by _place_subject_piece.
// Allocation exceptions propagate without interception; moved pieces are not restored on failure.
static void _clipper_pl_rejoin(Polylines &pieces, const Points &subject, std::vector<SubjectInterval> *gaps)
{
    struct PlacedPiece
    {
        Polyline polyline;
        double   start;
        double   end;
    };
    if (pieces.empty())
        return;
    std::vector<PlacedPiece> placed;
    placed.reserve(pieces.size());
    const SubjectSegments segments(subject);
    for (Polyline &piece : pieces) {
        const SubjectInterval interval = _place_subject_piece(piece, segments);
        placed.push_back({std::move(piece), interval.first, interval.second});
    }
    std::sort(placed.begin(), placed.end(), [](const PlacedPiece &a, const PlacedPiece &b) { return a.start < b.start; });

    pieces.clear();
    double last_end = 0.;
    for (PlacedPiece &piece : placed) {
        if (!pieces.empty() && std::abs(piece.start - last_end) < double(SCALED_EPSILON)) {
            Points &previous = pieces.back().points;
            previous.insert(previous.end(), piece.polyline.points.begin() + 1, piece.polyline.points.end());
            if (gaps != nullptr)
                gaps->emplace_back(std::min(last_end, piece.start), std::max(last_end, piece.start));
        } else {
            pieces.push_back(std::move(piece.polyline));
        }
        last_end = std::max(last_end, piece.end);
    }
}

template<typename PathsProvider1, typename PathsProvider2>
static PreparedPolylineClip _clipper_pl_open_prepare(PathsProvider1 &&subject, PathsProvider2 &&clip)
{
    // read input
    PreparedPolylineClip prepared;
    ClipperLib::Paths &input_subject = prepared.subject;
    for (const ClipperLib::Path& pg : subject)
        input_subject.push_back(pg);
    ClipperLib::Paths &input_clip = prepared.clip;
    for (const ClipperLib::Path& pg : clip)
        input_clip.push_back(pg);
    if (input_subject.size() == 1 && input_subject.front().size() >= 2)
        for (const ClipperLib::IntPoint &pt : input_subject.front())
            prepared.single_subject.emplace_back(pt.x(), pt.y());

    //scale to have some more precision to do some Y-bugfix
    scaleClipperPolygons(input_subject);
    scaleClipperPolygons(input_clip);

    //perform xy safing : if a line is on the same Y, clipper may not pick the good point.
    for (ClipperLib::Paths* input : { &input_subject, &input_clip }) {
        for (ClipperLib::Path& path : *input) {
            coord_t lastx = 0;
            coord_t lasty = 0;
            for (ClipperLib::IntPoint& pt : path) {
                {
                    //add something from the x() to allow points to be equal even if in different collection
                    ClipperLib::cInt dy = pt.x() & 0xFFFF;
                    dy ^= ((pt.x()>>16) & 0xFFFF);
#ifndef CLIPPERLIB_INT32
                    dy ^= ((pt.x()>>32) & 0xFFFF);
                    dy ^= ((pt.x()>>48) & 0xFFFF);
#endif
                    assert(dy >= 0 && dy <= 0xFFFF);
                    ClipperLib::cInt dx = pt.y() & 0xFFFF;
                    dx ^= ((pt.y()>>16) & 0xFFFF);
#ifndef CLIPPERLIB_INT32
                    dx ^= ((pt.y()>>32) & 0xFFFF);
                    dx ^= ((pt.y()>>48) & 0xFFFF);
#endif
                    assert(dx >= 0 && dx <= 0xFFFF);
                    pt.x() += dx;
                    pt.y() += dy;
                }
                //just to be sure
                if (lastx == pt.x()) {
                    // this can create artifacts, as two identical point aren't identical anymore.
                    // But it's better to have a little point returned instead of a wierd result.
                    // note: it also trigger when x==y, but it's okay
                    pt.x() += 2048;// well below CLIPPER_OFFSET_POWER_OF_2, need also to be high enough that it won't be reduce to 0 if cut near an end
                }
                if (lasty == pt.y()) {
                    pt.y() += 2048;
                }
                lastx = pt.x();
                lasty = pt.y();
            }
        }
    }

    return prepared;
}

static Polylines _clipper_pl_open_execute(const PreparedPolylineClip &input, ClipperLib::ClipType clipType,
                                          std::vector<SubjectInterval> *gaps = nullptr)
{
    ClipperLib::Clipper clipper;
    // The coordinates are scaled up, so is the distance at which output vertices are merged.
    clipper.CleanDistance(double(SCALED_EPSILON) * CLIPPER_OFFSET_SCALE);
    clipper.AddPaths(input.subject, ClipperLib::ptSubject, false);
    clipper.AddPaths(input.clip, ClipperLib::ptClip, true);

    ClipperLib::PolyTree retval;
    clipper.Execute(clipType, retval, ClipperLib::pftNonZero, ClipperLib::pftNonZero);

    //restore good y
    std::vector<ClipperLib::PolyNode*> to_check;
    to_check.push_back(&retval);
    while (!to_check.empty()) {
        ClipperLib::PolyNode* node = to_check.back();
        to_check.pop_back();
        for (ClipperLib::IntPoint& pit : node->Contour) {
            pit.x() += CLIPPER_OFFSET_SCALE_ROUNDING_DELTA;
            pit.y() += CLIPPER_OFFSET_SCALE_ROUNDING_DELTA;
            pit.x() >>= CLIPPER_OFFSET_POWER_OF_2;
            pit.y() >>= CLIPPER_OFFSET_POWER_OF_2;
        }
        //note: moving in Y may create 0-length segment, so it needs an extra post-processing step to remove these duplicate points.
        for (size_t idx = 1; idx < node->Contour.size(); ++idx) {
            ClipperLib::IntPoint& pit = node->Contour[idx];
            ClipperLib::IntPoint& previous = node->Contour[idx - 1];
            // unscaling remove too small differences. The equality is enough.
            if (pit.x() == previous.x() && pit.y() == previous.y()) {
                node->Contour.erase(node->Contour.begin() + idx);
                --idx;
            }
        }
        //be sure you don't save 1-point paths
        if (node->Contour.size() == 1)
            node->Contour.clear();
        to_check.insert(to_check.end(), node->Childs.begin(), node->Childs.end());
    }

    Polylines pieces = PolyTreeToPolylines(std::move(retval));
    if (!input.single_subject.empty())
        _clipper_pl_rejoin(pieces, input.single_subject, gaps);
    return pieces;
}

template<typename PathsProvider1, typename PathsProvider2>
Polylines _clipper_pl_open(ClipperLib::ClipType clipType, PathsProvider1 &&subject, PathsProvider2 &&clip)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);
    return _clipper_pl_open_execute(
        _clipper_pl_open_prepare(std::forward<PathsProvider1>(subject), std::forward<PathsProvider2>(clip)), clipType);
}

// Shared body of the split_pl() overloads: both operations run on the same prepared input.
// Gaps are only glued (and tiny pieces only dropped) for a single subject path.
// Providers are borrowed to prepare local paths; the returned pair owns the inside/outside pieces,
// oriented only for a single subject path. Nondegenerate pieces are ensured by execution; closed
// arrivals use total subject length. Allocation failures propagate without interception; a Clipper
// failure is only reported by Clipper::Execute's return value, which this call ignores;
// no restoration of moved pieces is promised on failure.
template<typename PathsProvider1, typename PathsProvider2>
static std::pair<Polylines, Polylines> _split_pl(PathsProvider1 &&subject, PathsProvider2 &&clip)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);
    const PreparedPolylineClip input =
        _clipper_pl_open_prepare(std::forward<PathsProvider1>(subject), std::forward<PathsProvider2>(clip));
    std::vector<SubjectInterval> inside_gaps;
    std::vector<SubjectInterval> outside_gaps;
    Polylines inside = _clipper_pl_open_execute(input, ClipperLib::ctIntersection, &inside_gaps);
    Polylines outside = _clipper_pl_open_execute(input, ClipperLib::ctDifference, &outside_gaps);
    // A stretch glued on one side was a piece shorter than SCALED_EPSILON on the other side: drop that
    // piece, located along the subject like in _clipper_pl_rejoin(), so that both sides still tile the
    // subject. The lambda borrows pieces and gaps, erases only pieces inside a glued stretch, never
    // a longer one, and leaves already oriented surviving pieces in the same direction.
    const auto drop_pieces_in = [&input](Polylines &pieces, const std::vector<SubjectInterval> &gaps) {
        if (gaps.empty() || pieces.empty())
            return;
        const double eps = double(SCALED_EPSILON);
        const SubjectSegments segments(input.single_subject);
        pieces.erase(std::remove_if(pieces.begin(), pieces.end(),
                                    [&](Polyline &piece) {
                                         const SubjectInterval interval = _place_subject_piece(piece, segments);
                                        return std::any_of(gaps.begin(), gaps.end(), [&](const SubjectInterval &gap) {
                                             return interval.first > gap.first - eps && interval.second < gap.second + eps;
                                        });
                                    }),
                     pieces.end());
    };
    drop_pieces_in(outside, inside_gaps);
    drop_pieces_in(inside, outside_gaps);
    return {std::move(inside), std::move(outside)};
}

std::pair<Polylines, Polylines> split_pl(const Polyline &subject, const ExPolygons &clip)
    { return _split_pl(ClipperUtils::SinglePathProvider(subject.points), ClipperUtils::ExPolygonsProvider(clip)); }
std::pair<Polylines, Polylines> split_pl(const Polylines &subject, const Polygons &clip)
    { return _split_pl(ClipperUtils::PolylinesProvider(subject), ClipperUtils::PolygonsProvider(clip)); }

void scaleClipperPolygons(ClipperLib_Z::Paths& polygons)
{
    for (ClipperLib_Z::Paths::iterator it = polygons.begin(); it != polygons.end(); ++it)
        for (ClipperLib_Z::Path::iterator pit = (*it).begin(); pit != (*it).end(); ++pit) {
            pit->x() <<= CLIPPER_OFFSET_POWER_OF_2;
            pit->y() <<= CLIPPER_OFFSET_POWER_OF_2;
            pit->z() <<= CLIPPER_OFFSET_POWER_OF_2;
        }
}
ClipperLib_Z::Paths clip_extrusion(const ClipperLib_Z::Paths& subjects, const ClipperLib_Z::Paths& clip, ClipperLib_Z::ClipType clipType)
{
    ClipperLib_Z::Clipper clipper;
    clipper.ZFillFunction([](const ClipperLib_Z::IntPoint& e1bot, const ClipperLib_Z::IntPoint& e1top, const ClipperLib_Z::IntPoint& e2bot,
        const ClipperLib_Z::IntPoint& e2top, ClipperLib_Z::IntPoint& pt) {
            // The clipping contour may be simplified by clipping it with a bounding box of "subject" path.
            // The clipping function used may produce self intersections outside of the "subject" bounding box. Such self intersections are 
            // harmless to the result of the clipping operation,
            // Both ends of each edge belong to the same source: Either they are from subject or from clipping path.
            assert(e1bot.z() >= 0 && e1top.z() >= 0);
            assert(e2bot.z() >= 0 && e2top.z() >= 0);
            assert((e1bot.z() == 0) == (e1top.z() == 0));
            assert((e2bot.z() == 0) == (e2top.z() == 0));

            // Start & end points of the clipped polyline (extrusion path with a non-zero width).
            ClipperLib_Z::IntPoint start = e1bot;
            ClipperLib_Z::IntPoint end = e1top;
            if (start.z() <= 0 && end.z() <= 0) {
                start = e2bot;
                end = e2top;
            }

            if (start.z() <= 0 && end.z() <= 0) {
                // Self intersection on the source contour.
                assert(start.z() == 0 && end.z() == 0);
                pt.z() = 0;
            } else {
                // Interpolate extrusion line width.
                assert(start.z() > 0 && end.z() > 0);

                double length = (end - start).head<2>().cast<double>().norm();
                double dist   = (pt - start).head<2>().cast<double>().norm();
                assert(length >= dist && dist > 0);
                double t          = std::sqrt(dist / length);

                pt.z() = start.z() + coord_t((end.z() - start.z()) * t);
            }
        });

    //scale to have some more precision to do some Y-bugfix like in _clipper_pl_open

    // read input
    ClipperLib_Z::Paths input_subject;
    for (const ClipperLib_Z::Path& pg : subjects)
        input_subject.push_back(pg);
    ClipperLib_Z::Paths input_clip;
    for (const ClipperLib_Z::Path& pg : clip)
        input_clip.push_back(pg);

    //scale to have some more precision to do some Y-bugfix
    scaleClipperPolygons(input_subject);
    scaleClipperPolygons(input_clip);
    
    //perform xy safing : if a line is on the same Y, clipper may not pick the good point.
    for (ClipperLib_Z::Paths* input : { &input_subject, &input_clip }) {
        for (ClipperLib_Z::Path& path : *input) {
            coord_t lastx = 0;
            coord_t lasty = 0;
            for (ClipperLib_Z::IntPoint& pt : path) {
                {
                    //add something from the x() to allow points to be equal even if in different collection
                    ClipperLib::cInt dy = pt.x() & 0xFFFF;
                    dy ^= ((pt.x()>>16) & 0xFFFF);
#ifndef CLIPPERLIB_INT32
                    dy ^= ((pt.x()>>32) & 0xFFFF);
                    dy ^= ((pt.x()>>48) & 0xFFFF);
#endif
                    assert(dy >= 0 && dy <= 0xFFFF);
                    ClipperLib::cInt dx = pt.y() & 0xFFFF;
                    dx ^= ((pt.y()>>16) & 0xFFFF);
#ifndef CLIPPERLIB_INT32
                    dx ^= ((pt.y()>>32) & 0xFFFF);
                    dx ^= ((pt.y()>>48) & 0xFFFF);
#endif
                    assert(dx >= 0 && dx <= 0xFFFF);
                    pt.x() += dx;
                    pt.y() += dy;
                }
                //just to be sure
                if (lastx == pt.x()) {
                    // this can create artifacts, as two identical point aren't identical anymore.
                    // But it's better to have a little point returned instead of a wierd result.
                    // note: it also trigger when x==y, but it's okay
                    pt.x() += 2048;// well below CLIPPER_OFFSET_POWER_OF_2, need also to be high enough that it won't be reduce to 0 if cut near an end
                }
                if (lasty == pt.y()) {
                    pt.y() += 2048;
                }
                lastx = pt.x();
                lasty = pt.y();
            }
        }
    }
    ////perform y safing : if a line is on the same Y, clipper may not pick the good point.
    ////note: if not enough, next time, add some of the X coordinate (modulo it so it's contained in the scaling part)
    //for (ClipperLib_Z::Paths* input : { &input_subject, &input_clip }) {
    //    for (ClipperLib_Z::Path& path : *input) {
    //        coord_t lasty = 0;
    //        for (ClipperLib_Z::IntPoint& pt : path) {
    //            if (lasty == pt.y()) {
    //                pt.y() += 2048;// well below CLIPPER_OFFSET_POWER_OF_2, need also to be high enough that it won't be reduce to 0 if cut near an end
    //            }
    //            lasty = pt.y();
    //        }
    //    }
    //}

    // now it's scaled, do the clip
    clipper.AddPaths(input_subject, ClipperLib_Z::ptSubject, false);
    clipper.AddPaths(input_clip, ClipperLib_Z::ptClip, true);

    ClipperLib_Z::Paths    clipped_paths;
    {
        ClipperLib_Z::PolyTree clipped_polytree;
        clipper.Execute(clipType, clipped_polytree, ClipperLib_Z::pftNonZero, ClipperLib_Z::pftNonZero);


        // unscale, while restoring good y
        std::vector<ClipperLib_Z::PolyNode*> to_check;
        to_check.push_back(&clipped_polytree);
        while (!to_check.empty()) {
            ClipperLib_Z::PolyNode* node = to_check.back();
            to_check.pop_back();
            for (ClipperLib_Z::IntPoint& pit : node->Contour) {
                pit.x() += CLIPPER_OFFSET_SCALE_ROUNDING_DELTA;
                pit.y() += CLIPPER_OFFSET_SCALE_ROUNDING_DELTA;
                pit.z() += CLIPPER_OFFSET_SCALE_ROUNDING_DELTA;
                pit.x() >>= CLIPPER_OFFSET_POWER_OF_2;
                pit.y() >>= CLIPPER_OFFSET_POWER_OF_2;
                pit.z() >>= CLIPPER_OFFSET_POWER_OF_2;
            }
            //note: moving in Y may create 0-length segment, so it needs an extra post-processing step to remove these duplicate points.
            for (size_t idx = 1; idx < node->Contour.size(); ++idx) {
                ClipperLib_Z::IntPoint& pit = node->Contour[idx];
                ClipperLib_Z::IntPoint& previous = node->Contour[idx - 1];
                // unscaling remove too small differences. The equality is enough.
                if (pit.x() == previous.x() && pit.y() == previous.y()) {
                    node->Contour.erase(node->Contour.begin() + idx);
                    --idx;
                }
            }
            //be sure you don't save 1-point paths
            if (node->Contour.size() == 1)
                node->Contour.clear();
            to_check.insert(to_check.end(), node->Childs.begin(), node->Childs.end());
        }

        //copy back to clipped_paths, to continue
        ClipperLib_Z::PolyTreeToPaths(clipped_polytree, clipped_paths);
    }

    // cleaning
    for (size_t i_path = 0; i_path < clipped_paths.size(); ++i_path) {
        ClipperLib_Z::Path &path = clipped_paths[i_path];
        for (size_t i_pt = 1; i_pt < path.size() - 1; i_pt++) {
            if ((path[i_pt - 1] - path[i_pt]).squaredNorm() < SCALED_EPSILON) {
                path.erase(path.begin() + i_pt);
                i_pt--;
            }
        }
    }

    // Clipped path could contain vertices from the clip with a Z coordinate equal to zero.
    // For those vertices, we must assign value based on the subject.
    // This happens only in sporadic cases.
    for (ClipperLib_Z::Path& path : clipped_paths)
        for (ClipperLib_Z::IntPoint& c_pt : path)
            if (c_pt.z() == 0) {
                const Point pt(c_pt.x(), c_pt.y());
                Point       projected_pt_min;
                const ClipperLib_Z::IntPoint* it_a = nullptr;
                const ClipperLib_Z::IntPoint* it_b = nullptr;
                auto        dist_sqr_min = std::numeric_limits<double>::max();
                Point      prev(0, 0);
                for (const ClipperLib_Z::Path& subject : subjects) {
                    // Now we must find the corresponding line on with this point is located and compute line width (Z coordinate).
                    if (subject.size() <= 2)
                        continue;

                    for (auto it = std::next(subject.begin()); it != subject.end(); ++it) {
                        Point curr(it->x(), it->y());
                        if (it_a == nullptr) {
                            assert(std::prev(it) == subject.begin());
                            prev = Point(subject.front().x(), subject.front().y());
                        }
                        Point projected_pt;
                        if (double dist_sqr = Line::distance_to_squared_abp(prev, curr, pt, &projected_pt); dist_sqr < dist_sqr_min) {
                            dist_sqr_min = dist_sqr;
                            projected_pt_min = projected_pt;
                            it_a = &*std::prev(it);
                            it_b = &*it;
                        }
                        prev = curr;
                    }

                    assert(dist_sqr_min <= SCALED_EPSILON);
                    assert(*it_a != subject.back());
                }

                const Point  pt_a(it_a->x(), it_a->y());
                const Point  pt_b(it_b->x(), it_b->y());
                const double line_len = (pt_b - pt_a).cast<double>().norm();
                const double dist = (projected_pt_min - pt_a).cast<double>().norm();
                c_pt.z() = coord_t(double(it_a->z()) + (dist / line_len) * double(it_b->z() - it_a->z()));
            }
    assert([&clipped_paths = std::as_const(clipped_paths)]() -> bool {
        for (const ClipperLib_Z::Path& path : clipped_paths)
            for (const ClipperLib_Z::IntPoint& pt : path)
                if (pt.z() <= 0)
                    return false;
        return true;
    }());

    return clipped_paths;
}


// If the split_at_first_point() call above happens to split the polygon inside the clipping area
// we would get two consecutive polylines instead of a single one, so we go through them in order
// to recombine continuous polylines.
static void _clipper_pl_recombine(Polylines &polylines)
{
    for (size_t i = 0; i < polylines.size(); ++i) {
        for (size_t j = i+1; j < polylines.size(); ++j) {
            if (polylines[i].points.back() == polylines[j].points.front()) {
                /* If last point of i coincides with first point of j,
                   append points of j to i and delete j */
                polylines[i].points.insert(polylines[i].points.end(), polylines[j].points.begin()+1, polylines[j].points.end());
                polylines.erase(polylines.begin() + j);
                --j;
            } else if (polylines[i].points.front() == polylines[j].points.back()) {
                /* If first point of i coincides with last point of j,
                   prepend points of j to i and delete j */
                polylines[i].points.insert(polylines[i].points.begin(), polylines[j].points.begin(), polylines[j].points.end()-1);
                polylines.erase(polylines.begin() + j);
                --j;
            } else if (polylines[i].points.front() == polylines[j].points.front()) {
                /* Since Clipper does not preserve orientation of polylines, 
                   also check the case when first point of i coincides with first point of j. */
                polylines[j].reverse();
                polylines[i].points.insert(polylines[i].points.begin(), polylines[j].points.begin(), polylines[j].points.end()-1);
                polylines.erase(polylines.begin() + j);
                --j;
            } else if (polylines[i].points.back() == polylines[j].points.back()) {
                /* Since Clipper does not preserve orientation of polylines, 
                   also check the case when last point of i coincides with last point of j. */
                polylines[j].reverse();
                polylines[i].points.insert(polylines[i].points.end(), polylines[j].points.begin()+1, polylines[j].points.end());
                polylines.erase(polylines.begin() + j);
                --j;
            }
        }
    }
}

template<typename PathProvider1, typename PathProvider2>
Polylines _clipper_pl_closed(ClipperLib::ClipType clipType, PathProvider1 &&subject, PathProvider2 &&clip)
{
    // Transform input polygons into open paths.
    ClipperLib::Paths paths;
    paths.reserve(subject.size());
    for (const Points &poly : subject) {
        // Emplace polygon, duplicate the 1st point.
        paths.push_back({});
        ClipperLib::Path &path = paths.back();
        path.reserve(poly.size() + 1);
        path = poly;
        path.emplace_back(poly.front());
    }
    // perform clipping
    Polylines retval = _clipper_pl_open(clipType, paths, std::forward<PathProvider2>(clip));
    _clipper_pl_recombine(retval);
    return retval;
}

Slic3r::Polylines diff_pl(const Slic3r::Polyline &subject, const Slic3r::Polygons &clip)
    { return _clipper_pl_open(ClipperLib::ctDifference, ClipperUtils::SinglePathProvider(subject.points), ClipperUtils::PolygonsProvider(clip)); }
Slic3r::Polylines diff_pl(const Slic3r::Polylines &subject, const Slic3r::Polygons &clip)
    { return _clipper_pl_open(ClipperLib::ctDifference, ClipperUtils::PolylinesProvider(subject), ClipperUtils::PolygonsProvider(clip)); }
Slic3r::Polylines diff_pl(const Slic3r::Polyline &subject, const Slic3r::ExPolygon &clip)
    { return _clipper_pl_open(ClipperLib::ctDifference, ClipperUtils::SinglePathProvider(subject.points), ClipperUtils::ExPolygonProvider(clip)); }
Slic3r::Polylines diff_pl(const Slic3r::Polyline &subject, const Slic3r::Polygon &clip)
    { return _clipper_pl_open(ClipperLib::ctDifference, ClipperUtils::SinglePathProvider(subject.points), ClipperUtils::SinglePathProvider(clip.points)); }
Slic3r::Polylines diff_pl(const Slic3r::Polyline &subject, const Slic3r::ExPolygons &clip)
    { return _clipper_pl_open(ClipperLib::ctDifference, ClipperUtils::SinglePathProvider(subject.points), ClipperUtils::ExPolygonsProvider(clip)); }
Slic3r::Polylines diff_pl(const Slic3r::Polylines &subject, const Slic3r::ExPolygon &clip)
    { return _clipper_pl_open(ClipperLib::ctDifference, ClipperUtils::PolylinesProvider(subject), ClipperUtils::ExPolygonProvider(clip)); }
Slic3r::Polylines diff_pl(const Slic3r::Polylines &subject, const Slic3r::ExPolygons &clip)
    { return _clipper_pl_open(ClipperLib::ctDifference, ClipperUtils::PolylinesProvider(subject), ClipperUtils::ExPolygonsProvider(clip)); }
Slic3r::Polylines diff_pl(const Slic3r::Polygons &subject, const Slic3r::Polygons &clip)
    { return _clipper_pl_closed(ClipperLib::ctDifference, ClipperUtils::PolygonsProvider(subject), ClipperUtils::PolygonsProvider(clip)); }
Slic3r::Polylines intersection_pl(const Slic3r::Polyline &subject, const Slic3r::Polygon &clip)
    { return _clipper_pl_open(ClipperLib::ctIntersection, ClipperUtils::SinglePathProvider(subject.points), ClipperUtils::SinglePathProvider(clip.points)); }
Slic3r::Polylines intersection_pl(const Slic3r::Polyline &subject, const Slic3r::Polygons &clip)
    { return _clipper_pl_open(ClipperLib::ctIntersection, ClipperUtils::SinglePathProvider(subject.points), ClipperUtils::PolygonsProvider(clip)); }
Slic3r::Polylines intersection_pl(const Slic3r::Polyline &subject, const Slic3r::ExPolygon &clip)
    { return _clipper_pl_open(ClipperLib::ctIntersection, ClipperUtils::SinglePathProvider(subject.points), ClipperUtils::ExPolygonProvider(clip)); }
Slic3r::Polylines intersection_pl(const Slic3r::Polyline &subject, const Slic3r::ExPolygons &clip)
    { return _clipper_pl_open(ClipperLib::ctIntersection, ClipperUtils::SinglePathProvider(subject.points), ClipperUtils::ExPolygonsProvider(clip)); }
Slic3r::Polylines intersection_pl(const Slic3r::Polylines &subject, const Slic3r::Polygon &clip)
    { return _clipper_pl_open(ClipperLib::ctIntersection, ClipperUtils::PolylinesProvider(subject), ClipperUtils::SinglePathProvider(clip.points)); }
Slic3r::Polylines intersection_pl(const Slic3r::Polylines &subject, const Slic3r::Polygons &clip)
    { return _clipper_pl_open(ClipperLib::ctIntersection, ClipperUtils::PolylinesProvider(subject), ClipperUtils::PolygonsProvider(clip)); }
Slic3r::Polylines intersection_pl(const Slic3r::Polylines &subject, const Slic3r::ExPolygon &clip)
    { return _clipper_pl_open(ClipperLib::ctIntersection, ClipperUtils::PolylinesProvider(subject), ClipperUtils::ExPolygonProvider(clip)); }
Slic3r::Polylines intersection_pl(const Slic3r::Polylines &subject, const Slic3r::ExPolygons &clip)
    { return _clipper_pl_open(ClipperLib::ctIntersection, ClipperUtils::PolylinesProvider(subject), ClipperUtils::ExPolygonsProvider(clip)); }
Slic3r::Polylines intersection_pl(const Slic3r::Polygons &subject, const Slic3r::Polygons &clip)
    { return _clipper_pl_closed(ClipperLib::ctIntersection, ClipperUtils::PolygonsProvider(subject), ClipperUtils::PolygonsProvider(clip)); }

Lines _clipper_ln(ClipperLib::ClipType clipType, const Lines &subject, const Polygons &clip)
{
    // convert Lines to Polylines
    Polylines polylines;
    polylines.reserve(subject.size());
    for (const Line &line : subject)
        polylines.emplace_back(Polyline(line.a, line.b));
    
    // perform operation
    polylines = _clipper_pl_open(clipType, ClipperUtils::PolylinesProvider(polylines), ClipperUtils::PolygonsProvider(clip));
    
    // convert Polylines to Lines
    Lines retval;
    for (Polylines::const_iterator polyline = polylines.begin(); polyline != polylines.end(); ++polyline)
        if (polyline->size() >= 2)
            //FIXME It may happen, that Clipper produced a polyline with more than 2 collinear points by clipping a single line with polygons. It is a very rare issue, but it happens, see GH #6933.
            retval.push_back({ polyline->front(), polyline->back() });
    return retval;
}

// Convert polygons / expolygons into ClipperLib::PolyTree using ClipperLib::pftEvenOdd, thus union will NOT be performed.
// If the contours are not intersecting, their orientation shall not be modified by union_pt().
ClipperLib::PolyTree union_pt(const Polygons &subject)
{
    return clipper_do<ClipperLib::PolyTree>(ClipperLib::ctUnion, ClipperUtils::PolygonsProvider(subject), ClipperUtils::EmptyPathsProvider(), ClipperLib::pftEvenOdd);
}
ClipperLib::PolyTree union_pt(const ExPolygons &subject)
{
    return clipper_do<ClipperLib::PolyTree>(ClipperLib::ctUnion, ClipperUtils::ExPolygonsProvider(subject), ClipperUtils::EmptyPathsProvider(), ClipperLib::pftEvenOdd);
}

// Simple spatial ordering of Polynodes
ClipperLib::PolyNodes order_nodes(const ClipperLib::PolyNodes &nodes)
{
    // collect ordering points
    Points ordering_points;
    ordering_points.reserve(nodes.size());
    
    for (const ClipperLib::PolyNode *node : nodes)
        ordering_points.emplace_back(
            Point(node->Contour.front().x(), node->Contour.front().y()));

    // perform the ordering
    ClipperLib::PolyNodes ordered_nodes =
        chain_clipper_polynodes(ordering_points, nodes);

    return ordered_nodes;
}

static void traverse_pt_noholes(const ClipperLib::PolyNodes &nodes, Polygons *out)
{
    foreach_node<e_ordering::ON>(nodes, [&out](const ClipperLib::PolyNode *node) 
    {
        traverse_pt_noholes(node->Childs, out);
        out->emplace_back(node->Contour);
        if (node->IsHole()) out->back().reverse(); // ccw
    });
}

static void traverse_pt_outside_in(ClipperLib::PolyNodes &&nodes, Polygons *retval)
{
    // collect ordering points
    Points ordering_points;
    ordering_points.reserve(nodes.size());
    for (const ClipperLib::PolyNode *node : nodes)
        ordering_points.emplace_back(node->Contour.front().x(), node->Contour.front().y());

    // Perform the ordering, push results recursively.
    //FIXME pass the last point to chain_clipper_polynodes?
    for (ClipperLib::PolyNode *node : chain_clipper_polynodes(ordering_points, nodes)) {
        retval->emplace_back(std::move(node->Contour));
        if (node->IsHole()) 
            // Orient a hole, which is clockwise oriented, to CCW.
            retval->back().reverse();
        // traverse the next depth
        traverse_pt_outside_in(std::move(node->Childs), retval);
    }
}

Polygons union_pt_chained_outside_in(const Polygons &subject)
{
    Polygons retval;
    traverse_pt_outside_in(union_pt(subject).Childs, &retval);
    return retval;
}

Polygons simplify_polygons(const Polygons &subject)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

    ClipperLib::Paths output;
        ClipperLib::Clipper c;
//    c.PreserveCollinear(true);
    //FIXME StrictlySimple is very expensive! Is it needed?
        c.StrictlySimple(true);
        c.AddPaths(ClipperUtils::PolygonsProvider(subject), ClipperLib::ptSubject, true);
        c.Execute(ClipperLib::ctUnion, output, ClipperLib::pftNonZero, ClipperLib::pftNonZero);

    // convert into Slic3r polygons
    return to_polygons(std::move(output));
}

ExPolygons simplify_polygons_ex(const Polygons &subject, bool preserve_collinear)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

    ClipperLib::PolyTree polytree;
    ClipperLib::Clipper c;
    if (preserve_collinear) c.PreserveCollinear(preserve_collinear);
    //FIXME StrictlySimple is very expensive! Is it needed?
    c.StrictlySimple(true);
    c.AddPaths(ClipperUtils::PolygonsProvider(subject), ClipperLib::ptSubject, true);
    c.Execute(ClipperLib::ctUnion, polytree, ClipperLib::pftNonZero, ClipperLib::pftNonZero);
    
    // convert into ExPolygons
    return PolyTreeToExPolygons(std::move(polytree));
}

Polygons top_level_islands(const Slic3r::Polygons &polygons)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

    // init Clipper
    ClipperLib::Clipper clipper;
    clipper.Clear();
    // perform union
    clipper.AddPaths(ClipperUtils::PolygonsProvider(polygons), ClipperLib::ptSubject, true);
    ClipperLib::PolyTree polytree;
    clipper.Execute(ClipperLib::ctUnion, polytree, ClipperLib::pftEvenOdd, ClipperLib::pftEvenOdd); 
    // Convert only the top level islands to the output.
    Polygons out;
    out.reserve(polytree.ChildCount());
    for (int i = 0; i < polytree.ChildCount(); ++i)
        out.emplace_back(std::move(polytree.Childs[i]->Contour));
    return out;
}

// Outer offset shall not split the input contour into multiples. It is expected, that the solution will be non empty and it will contain just a single polygon.
ClipperLib::Paths fix_after_outer_offset(
	const ClipperLib::Path 		&input, 
													// combination of default prameters to correspond to void ClipperOffset::Execute(Paths& solution, double delta)
													// to produce a CCW output contour from CCW input contour for a positive offset.
	ClipperLib::PolyFillType 	 filltype, 			// = ClipperLib::pftPositive
	bool 						 reverse_result)	// = false
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

  	ClipperLib::Paths solution;
  	if (! input.empty()) {
		ClipperLib::Clipper clipper;
	  	clipper.AddPath(input, ClipperLib::ptSubject, true);
		clipper.ReverseSolution(reverse_result);
		clipper.Execute(ClipperLib::ctUnion, solution, filltype, filltype);
	}
    return solution;
}

// Inner offset may split the source contour into multiple contours, but one resulting contour shall not lie inside the other.
ClipperLib::Paths fix_after_inner_offset(
	const ClipperLib::Path 		&input, 
													// combination of default prameters to correspond to void ClipperOffset::Execute(Paths& solution, double delta)
													// to produce a CCW output contour from CCW input contour for a negative offset.
	ClipperLib::PolyFillType 	 filltype, 			// = ClipperLib::pftNegative
	bool 						 reverse_result) 	// = true
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

  	ClipperLib::Paths solution;
  	if (! input.empty()) {
		ClipperLib::Clipper clipper;
		clipper.AddPath(input, ClipperLib::ptSubject, true);
		ClipperLib::IntRect r = clipper.GetBounds();
		r.left -= 10; r.top -= 10; r.right += 10; r.bottom += 10;
		if (filltype == ClipperLib::pftPositive)
			clipper.AddPath({ ClipperLib::IntPoint(r.left, r.bottom), ClipperLib::IntPoint(r.left, r.top), ClipperLib::IntPoint(r.right, r.top), ClipperLib::IntPoint(r.right, r.bottom) }, ClipperLib::ptSubject, true);
		else
			clipper.AddPath({ ClipperLib::IntPoint(r.left, r.bottom), ClipperLib::IntPoint(r.right, r.bottom), ClipperLib::IntPoint(r.right, r.top), ClipperLib::IntPoint(r.left, r.top) }, ClipperLib::ptSubject, true);
		clipper.ReverseSolution(reverse_result);
		clipper.Execute(ClipperLib::ctUnion, solution, filltype, filltype);
		if (! solution.empty())
			solution.erase(solution.begin());
	}
	return solution;
}

ClipperLib::Path mittered_offset_path_scaled(const Points &contour, const std::vector<float> &deltas, double miter_limit)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

	assert(contour.size() == deltas.size());

#ifndef NDEBUG
	// Verify that the deltas are either all positive, or all negative.
	bool positive = false;
	bool negative = false;
	for (float delta : deltas)
		if (delta < 0.f)
			negative = true;
		else if (delta > 0.f)
			positive = true;
	assert(! (negative && positive));
#endif /* NDEBUG */

	ClipperLib::Path out;

	if (deltas.size() > 2)
	{
		out.reserve(contour.size() * 2);

		// Clamp miter limit to 2.
		miter_limit = (miter_limit > 2.) ? 2. / (miter_limit * miter_limit) : 0.5;
		
		// perpenduclar vector
		auto   perp = [](const Vec2d &v) -> Vec2d { return Vec2d(v.y(), - v.x()); };

		// Add a new point to the output, scale by CLIPPER_OFFSET_SCALE and round to ClipperLib::cInt.
		auto   add_offset_point = [&out](Vec2d pt) {
            pt += Vec2d(0.5 - (pt.x() < 0), 0.5 - (pt.y() < 0));
			out.emplace_back(ClipperLib::cInt(pt.x()), ClipperLib::cInt(pt.y()));
		};

		// Minimum edge length, squared.
		double lmin  = static_cast<double>(*std::max_element(deltas.begin(), deltas.end()) * ClipperOffsetShortestEdgeFactor);
		double l2min = lmin * lmin;
		// Minimum angle to consider two edges to be parallel.
		// Vojtech's estimate.
//		const double sin_min_parallel = EPSILON + 1. / double(CLIPPER_OFFSET_SCALE);
		// Implementation equal to Clipper.
		const double sin_min_parallel = 1.;

		// Find the last point further from pt by l2min.
		Vec2d  pt     = contour.front().cast<double>();
		size_t iprev  = contour.size() - 1;
		Vec2d  ptprev;
		for (; iprev > 0; -- iprev) {
			ptprev = contour[iprev].cast<double>();
			if ((ptprev - pt).squaredNorm() > l2min)
				break;
		}

		if (iprev != 0) {
			size_t ilast = iprev;
			// Normal to the (pt - ptprev) segment.
			Vec2d nprev = perp(pt - ptprev).normalized();
			for (size_t i = 0; ; ) {
				// Find the next point further from pt by l2min.
				size_t j = i + 1;
				Vec2d ptnext;
				for (; j <= ilast; ++ j) {
					ptnext = contour[j].cast<double>();
					double l2 = (ptnext - pt).squaredNorm();
					if (l2 > l2min)
						break;
				}
				if (j > ilast) {
					assert(i <= ilast);
					// If the last edge is too short, merge it with the previous edge.
					i = ilast;
					ptnext = contour.front().cast<double>();
				}

				// Normal to the (ptnext - pt) segment.
				Vec2d nnext  = perp(ptnext - pt).normalized();

				double delta  = deltas[i];
				double sin_a  = std::clamp(cross2(nprev, nnext), -1., 1.);
				double convex = sin_a * delta;
				if (convex <= - sin_min_parallel) {
					// Concave corner.
					add_offset_point(pt + nprev * delta);
					add_offset_point(pt);
					add_offset_point(pt + nnext * delta);
				} else {
					double dot = nprev.dot(nnext);
					if (convex < sin_min_parallel && dot > 0.) {
						// Nearly parallel.
						add_offset_point((nprev.dot(nnext) > 0.) ? (pt + nprev * delta) : pt);
					} else {
						// Convex corner, possibly extremely sharp if convex < sin_min_parallel.
						double r = 1. + dot;
					  	if (r >= miter_limit)
							add_offset_point(pt + (nprev + nnext) * (delta / r));
					  	else {
							double dx = std::tan(std::atan2(sin_a, dot) / 4.);
							Vec2d  newpt1 = pt + (nprev - perp(nprev) * dx) * delta;
							Vec2d  newpt2 = pt + (nnext + perp(nnext) * dx) * delta;
#ifndef NDEBUG
							Vec2d vedge = 0.5 * (newpt1 + newpt2) - pt;
							double dist_norm = vedge.norm();
							assert(std::abs(dist_norm - std::abs(delta)) < SCALED_EPSILON);
#endif /* NDEBUG */
							add_offset_point(newpt1);
							add_offset_point(newpt2);
					  	}
					}
				}

				if (i == ilast)
					break;

				ptprev = pt;
				nprev  = nnext;
				pt     = ptnext;
				i = j;
			}
		}
	}

#if 0
	{
		ClipperLib::Path polytmp(out);
		unscaleClipperPolygon(polytmp);
		Slic3r::Polygon offsetted(std::move(polytmp));
		BoundingBox bbox = get_extents(contour);
		bbox.merge(get_extents(offsetted));
		static int iRun = 0;
		SVG svg(debug_out_path("mittered_offset_path_scaled-%d.svg", iRun ++).c_str(), bbox);
		svg.draw_outline(Polygon(contour), "blue", scale_(0.01));
		svg.draw_outline(offsetted, "red", scale_(0.01));
		svg.draw(contour, "blue", scale_(0.03));
		svg.draw((Points)offsetted, "blue", scale_(0.03));
	}
#endif

	return out;
}

static void variable_offset_inner_raw(const ExPolygon &expoly, const std::vector<std::vector<float>> &deltas, double miter_limit, ClipperLib::Paths &contours, ClipperLib::Paths &holes)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

#ifndef NDEBUG
	// Verify that the deltas are all non positive.
	for (const std::vector<float> &ds : deltas)
		for (float delta : ds)
			assert(delta <= 0.);
	assert(expoly.holes.size() + 1 == deltas.size());
    assert(ClipperLib::Area(expoly.contour.points) > 0.);
    for (auto &h : expoly.holes)
        assert(ClipperLib::Area(h.points) < 0.);
#endif /* NDEBUG */

	// 1) Offset the outer contour.
    contours = fix_after_inner_offset(mittered_offset_path_scaled(expoly.contour.points, deltas.front(), miter_limit), ClipperLib::pftNegative, true);
#ifndef NDEBUG
    // Shrinking a contour may split it into pieces, but never create a new hole inside the contour.
	for (auto &c : contours)
		assert(ClipperLib::Area(c) > 0.);
#endif /* NDEBUG */

	// 2) Offset the holes one by one, collect the results.
	holes.reserve(expoly.holes.size());
    for (const Polygon &hole : expoly.holes)
		append(holes, fix_after_outer_offset(mittered_offset_path_scaled(hole.points, deltas[1 + &hole - expoly.holes.data()], miter_limit), ClipperLib::pftNegative, false));
#ifndef NDEBUG
    // Offsetting a hole curve of a C shape may close the C into a ring with a new hole inside, thus creating a hole inside a hole shape, thus a hole will be created with negative area
    // and the following test will fail.
//    for (auto &c : holes)
//        assert(ClipperLib::Area(c) > 0.);
#endif /* NDEBUG */
}

Polygons variable_offset_inner(const ExPolygon &expoly, const std::vector<std::vector<float>> &deltas, double miter_limit)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

    ClipperLib::Paths contours, holes;
    variable_offset_inner_raw(expoly, deltas, miter_limit, contours, holes);

	// Subtract holes from the contours.
	ClipperLib::Paths output;
	if (holes.empty())
		output = std::move(contours);
	else {
		ClipperLib::Clipper clipper;
		clipper.Clear();
		clipper.AddPaths(contours, ClipperLib::ptSubject, true);
        // Holes may contain holes in holes produced by expanding a C hole shape.
        // The situation is processed correctly by Clipper diff operation.
		clipper.AddPaths(holes, ClipperLib::ptClip, true);
		clipper.Execute(ClipperLib::ctDifference, output, ClipperLib::pftNonZero, ClipperLib::pftNonZero);
	}

	return to_polygons(std::move(output));
}

ExPolygons variable_offset_inner_ex(const ExPolygon &expoly, const std::vector<std::vector<float>> &deltas, double miter_limit)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

    ClipperLib::Paths contours, holes;
    variable_offset_inner_raw(expoly, deltas, miter_limit, contours, holes);

    // Subtract holes from the contours.
	ExPolygons output;
	if (holes.empty()) {
		output.reserve(contours.size());
        // Shrinking a CCW contour may only produce more CCW contours, but never new holes.
		for (ClipperLib::Path &path : contours) 
			output.emplace_back(std::move(path));
	} else {
		ClipperLib::Clipper clipper;
		clipper.AddPaths(contours, ClipperLib::ptSubject, true);
        // Holes may contain holes in holes produced by expanding a C hole shape.
        // The situation is processed correctly by Clipper diff operation, producing concentric expolygons.
		clipper.AddPaths(holes, ClipperLib::ptClip, true);
	    ClipperLib::PolyTree polytree;
		clipper.Execute(ClipperLib::ctDifference, polytree, ClipperLib::pftNonZero, ClipperLib::pftNonZero);
	    output = PolyTreeToExPolygons(std::move(polytree));
	}

	return output;
}

static void variable_offset_outer_raw(const ExPolygon &expoly, const std::vector<std::vector<float>> &deltas, double miter_limit, ClipperLib::Paths &contours, ClipperLib::Paths &holes)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

#ifndef NDEBUG
	// Verify that the deltas are all non positive.
    for (const std::vector<float> &ds : deltas)
		for (float delta : ds)
            assert(delta >= 0.);
	assert(expoly.holes.size() + 1 == deltas.size());
    assert(ClipperLib::Area(expoly.contour.points) > 0.);
    for (auto &h : expoly.holes)
        assert(ClipperLib::Area(h.points) < 0.);
#endif /* NDEBUG */

	// 1) Offset the outer contour.
    contours = fix_after_outer_offset(mittered_offset_path_scaled(expoly.contour.points, deltas.front(), miter_limit), ClipperLib::pftPositive, false);
    // Inflating a contour must not remove it.
    assert(contours.size() >= 1);
#ifndef NDEBUG
    // Offsetting a positive curve of a C shape may close the C into a ring with hole shape, thus a hole will be created with negative area
    // and the following test will fail.
//  for (auto &c : contours)
//      assert(ClipperLib::Area(c) > 0.);
#endif /* NDEBUG */

	// 2) Offset the holes one by one, collect the results.
	holes.reserve(expoly.holes.size());
	for (const Polygon& hole : expoly.holes)
        append(holes, fix_after_inner_offset(mittered_offset_path_scaled(hole.points, deltas[1 + &hole - expoly.holes.data()], miter_limit), ClipperLib::pftPositive, true));
    //tiny holes can be reduced to giberish, get rid of them.
    for (auto it = holes.begin(); it != holes.end();)
        //if (ClipperLib::Area(*it) < double(CLIPPER_OFFSET_SCALE) * double(CLIPPER_OFFSET_SCALE)) { // sice PS 2.4, there is no clipperscale
        if (ClipperLib::Area(*it) < double(SCALED_EPSILON) * double(SCALED_EPSILON)) {
            it = holes.erase(it);
        }
        else ++it;
#ifndef NDEBUG
    // Shrinking a hole may split it into pieces, but never create a new hole inside a hole.
	for (auto &c : holes)
		assert(ClipperLib::Area(c) > 0.);
#endif /* NDEBUG */
}

Polygons variable_offset_outer(const ExPolygon &expoly, const std::vector<std::vector<float>> &deltas, double miter_limit)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

    ClipperLib::Paths contours, holes;
    variable_offset_outer_raw(expoly, deltas, miter_limit, contours, holes);

    // Subtract holes from the contours.
    ClipperLib::Paths output;
    if (holes.empty())
        output = std::move(contours);
    else {
        //FIXME the difference is not needed as the holes may never intersect with other holes.
        ClipperLib::Clipper clipper;
        clipper.Clear();
        clipper.AddPaths(contours, ClipperLib::ptSubject, true);
        clipper.AddPaths(holes, ClipperLib::ptClip, true);
        clipper.Execute(ClipperLib::ctDifference, output, ClipperLib::pftNonZero, ClipperLib::pftNonZero);
    }

    return to_polygons(std::move(output));
}

ExPolygons variable_offset_outer_ex(const ExPolygon &expoly, const std::vector<std::vector<float>> &deltas, double miter_limit)
{
    CLIPPER_UTILS_TIME_LIMIT_MILLIS(CLIPPER_UTILS_TIME_LIMIT_DEFAULT);

    ClipperLib::Paths contours, holes;
    variable_offset_outer_raw(expoly, deltas, miter_limit, contours, holes);

	// Subtract holes from the contours.
	ExPolygons output;
	if (holes.empty()) {
		output.reserve(1);
        if (contours.size() > 1) {
            // One expolygon with holes created by closing a C shape. Which is which?
            output.push_back({});
            ExPolygon &out = output.back();
            out.holes.reserve(contours.size() - 1);
    		for (ClipperLib::Path &path : contours) {
                if (ClipperLib::Area(path) > 0) {
                    // Only one contour with positive area is expected to be created by an outer offset of an ExPolygon.
                    assert(out.contour.empty());
                    out.contour.points = std::move(path);
                } else
                    out.holes.push_back(Polygon{ std::move(path) });
            }
	} else {
            // Single contour must be CCW.
            assert(contours.size() == 1);
            assert(ClipperLib::Area(contours.front()) > 0);
            output.push_back(ExPolygon{ std::move(contours.front()) });
        }
	} else {
        //FIXME the difference is not needed as the holes may never intersect with other holes.
		ClipperLib::Clipper clipper;
        // Contours may have holes if they were created by closing a C shape.
		clipper.AddPaths(contours, ClipperLib::ptSubject, true);
		clipper.AddPaths(holes, ClipperLib::ptClip, true);
	    ClipperLib::PolyTree polytree;
		clipper.Execute(ClipperLib::ctDifference, polytree, ClipperLib::pftNonZero, ClipperLib::pftNonZero);
	    output = PolyTreeToExPolygons(std::move(polytree));
	}

    assert(output.size() == 1);
	return output;
}

}
