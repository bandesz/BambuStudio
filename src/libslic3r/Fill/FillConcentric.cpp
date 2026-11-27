#include "../AABBTreeLines.hpp"
#include "../ClipperUtils.hpp"
#include "../ExPolygon.hpp"
#include "../Surface.hpp"
#include "../VariableWidth.hpp"
#include "Arachne/WallToolPaths.hpp"

#include "FillConcentric.hpp"
#include <libslic3r/ShortestPath.hpp>

#include <algorithm>
#include <cmath>

namespace Slic3r {

// Both boundary loops are already present. Only space intermediate loops
// from one side when the hole follows the outer contour at a uniform inset.
static bool fill_uniform_frame(const ExPolygon &island, coord_t spacing, Polygons &loops)
{
    if (island.holes.size() != 1)
        return false;
    const Polygon &hole = island.holes.front();
    // Area divided by mean perimeter measures the perpendicular wall width,
    // including for rectangular frames whose corner diagonals are longer.
    const double width = 2. * island.area() / (island.contour.length() + hole.length());
    const double tolerance = 0.6 * spacing;
    if (width <= tolerance ||
        !diff_ex(hole, offset_ex(island.contour, float(tolerance - width))).empty() ||
        !diff_ex(offset_ex(island.contour, float(-width - tolerance)), Polygons{hole}).empty())
        return false;

    const int intervals = int(std::lround(width / spacing));
    if (intervals <= 1)
        return true;

    // Spread small variations in width across the entire band. Project
    // each vertex only once, even on a wide or finely tessellated rim.
    AABBTreeLines::LinesDistancer<Line> edges(hole.lines());
    std::vector<Vec2d> displacements;
    displacements.reserve(island.contour.size());
    for (const Point &p : island.contour.points)
        displacements.emplace_back(std::get<2>(edges.distance_from_lines_extra<false>(p)) - p.cast<double>());

    const size_t initial_size = loops.size();
    for (int i = 1; i < intervals; ++i) {
        Polygon ring;
        ring.points.reserve(island.contour.size());
        for (size_t j = 0; j < displacements.size(); ++j) {
            const Vec2d pt = island.contour.points[j].cast<double>() + displacements[j] * (double(i) / intervals);
            ring.points.emplace_back(coord_t(std::lround(pt.x())), coord_t(std::lround(pt.y())));
        }
        // A chord between projected vertices can cut across a curved hole
        // or leave a concave contour even when both vertices are inside.
        if (!island.contains(ring.split_at_first_point())) {
            loops.resize(initial_size);
            return false;
        }
        loops.emplace_back(std::move(ring));
    }
    return true;
}

void FillConcentric::_fill_surface_single(
    const FillParams                &params, 
    unsigned int                     thickness_layers,
    const std::pair<float, Point>   &direction, 
    ExPolygon                        expolygon,
    Polylines                       &polylines_out)
{
    // no rotation is supported for this infill pattern
    BoundingBox bounding_box = expolygon.contour.bounding_box();
    
    coord_t min_spacing = scale_(this->spacing);
    if (min_spacing <= 0 || params.density <= 0.f)
        return;
    coord_t distance = coord_t(min_spacing / params.density);
    
    if (params.density > 0.9999f && !params.dont_adjust) {
        distance = this->_adjust_solid_spacing(bounding_box.size()(0), distance);
        this->spacing = unscale<double>(distance);
    }

    Polygons loops = to_polygons(expolygon);
    if (params.density <= 0.9999f) {
        ExPolygons last { std::move(expolygon) };
        while (!last.empty()) {
            last = offset2_ex(last, -(distance + min_spacing/2), +min_spacing/2);
            append(loops, to_polygons(last));
        }
    } else if (!fill_uniform_frame(expolygon, distance, loops)) {
        // Process each surviving component independently. A narrow neck can
        // disappear long before either of the lobes has been filled.
        ExPolygons pending { std::move(expolygon) };
        while (!pending.empty()) {
            ExPolygon island = std::move(pending.back());
            pending.pop_back();
            ExPolygons next = offset_ex(island, -float(distance));
            if (next.empty() && island.holes.empty()) {
                // Close a core wider than a bead without doubling up the
                // preceding loop. Five halvings resolve 0.45 mm to 0.014 mm.
                float lo = 0.f, hi = float(distance);
                for (int i = 0; i < 5; ++i) {
                    const float mid = (lo + hi) * 0.5f;
                    ExPolygons core = offset_ex(island, -mid);
                    if (core.empty() && i == 0)
                        break;
                    if (core.empty())
                        hi = mid;
                    else {
                        lo = mid;
                        next = std::move(core);
                    }
                }
                append(loops, to_polygons(std::move(next)));
                continue;
            }
            const double area = island.area();
            for (ExPolygon &part : next) {
                if (part.area() >= area)
                    continue;
                append(loops, to_polygons(part));
                pending.emplace_back(std::move(part));
            }
        }
    }

    // generate paths from the outermost to the innermost, to avoid
    // adhesion problems of the first central tiny loops
    loops = union_pt_chained_outside_in(loops);
    
    // split paths using a nearest neighbor search
    size_t iPathFirst = polylines_out.size();
    Point last_pos(0, 0);
    for (const Polygon &loop : loops) {
        polylines_out.emplace_back(loop.split_at_index(last_pos.nearest_point_index(loop.points)));
        last_pos = polylines_out.back().last_point();
    }

    // clip the paths to prevent the extruder from getting exactly on the first point of the loop
    // Keep valid paths only.
    size_t j = iPathFirst;
    for (size_t i = iPathFirst; i < polylines_out.size(); ++ i) {
        polylines_out[i].clip_end(this->loop_clipping);
        if (polylines_out[i].is_valid()) {
            if (j < i)
                polylines_out[j] = std::move(polylines_out[i]);
            ++ j;
        }
    }
    if (j < polylines_out.size())
        polylines_out.erase(polylines_out.begin() + j, polylines_out.end());
    //TODO: return ExtrusionLoop objects to get better chained paths,
    // otherwise the outermost loop starts at the closest point to (0, 0).
    // We want the loops to be split inside the G-code generator to get optimum path planning.
}

void FillConcentric::_fill_surface_single(const FillParams& params,
    unsigned int                   thickness_layers,
    const std::pair<float, Point>& direction,
    ExPolygon                      expolygon,
    ThickPolylines& thick_polylines_out)
{
    assert(params.use_arachne);
    assert(this->print_config != nullptr && this->print_object_config != nullptr);

    // no rotation is supported for this infill pattern
    Point   bbox_size = expolygon.contour.bounding_box().size();
    coord_t min_spacing = scaled<coord_t>(this->spacing);

    if (params.density > 0.9999f && !params.dont_adjust) {
        coord_t                loops_count = std::max(bbox_size.x(), bbox_size.y()) / min_spacing + 1;
        Polygons               polygons = offset(expolygon, float(min_spacing) / 2.f);

        // Multi-diameter: scale Arachne thresholds by the nozzle that prints this fill.
        double nozzle_diameter = params.flow.nozzle_diameter();
        if (nozzle_diameter <= EPSILON)
            nozzle_diameter = *std::min_element(print_config->nozzle_diameter.values.begin(), print_config->nozzle_diameter.values.end());
        Arachne::WallToolPathsParams input_params;
        input_params.min_bead_width = 0.85 * nozzle_diameter;
        input_params.min_feature_size = 0.25 * nozzle_diameter;
        input_params.wall_transition_length = 1.0 * nozzle_diameter;
        input_params.wall_transition_angle = 10;
        input_params.wall_transition_filter_deviation = 0.25 * nozzle_diameter;
        input_params.wall_distribution_count = 1;

        Arachne::WallToolPaths wallToolPaths(polygons, min_spacing, min_spacing, loops_count, 0, params.layer_height, input_params);

        std::vector<Arachne::VariableWidthLines>    loops = wallToolPaths.getToolPaths();
        std::vector<const Arachne::ExtrusionLine*> all_extrusions;
        for (Arachne::VariableWidthLines& loop : loops) {
            if (loop.empty())
                continue;
            for (const Arachne::ExtrusionLine& wall : loop)
                all_extrusions.emplace_back(&wall);
        }

        // Split paths using a nearest neighbor search.
        size_t firts_poly_idx = thick_polylines_out.size();
        Point  last_pos(0, 0);
        for (const Arachne::ExtrusionLine* extrusion : all_extrusions) {
            if (extrusion->empty())
                continue;

            ThickPolyline thick_polyline = Arachne::to_thick_polyline(*extrusion);
            if (extrusion->is_closed && thick_polyline.points.front() == thick_polyline.points.back() && thick_polyline.width.front() == thick_polyline.width.back()) {
                thick_polyline.points.pop_back();
                assert(thick_polyline.points.size() * 2 == thick_polyline.width.size());
                int nearest_idx = last_pos.nearest_point_index(thick_polyline.points);
                std::rotate(thick_polyline.points.begin(), thick_polyline.points.begin() + nearest_idx, thick_polyline.points.end());
                std::rotate(thick_polyline.width.begin(), thick_polyline.width.begin() + 2 * nearest_idx, thick_polyline.width.end());
                thick_polyline.points.emplace_back(thick_polyline.points.front());
            }
            thick_polylines_out.emplace_back(std::move(thick_polyline));
            last_pos = thick_polylines_out.back().last_point();
        }

        // clip the paths to prevent the extruder from getting exactly on the first point of the loop
        // Keep valid paths only.
        size_t j = firts_poly_idx;
        for (size_t i = firts_poly_idx; i < thick_polylines_out.size(); ++i) {
            thick_polylines_out[i].clip_end(this->loop_clipping);
            if (thick_polylines_out[i].is_valid()) {
                if (j < i)
                    thick_polylines_out[j] = std::move(thick_polylines_out[i]);
                ++j;
            }
        }
        if (j < thick_polylines_out.size())
            thick_polylines_out.erase(thick_polylines_out.begin() + int(j), thick_polylines_out.end());

        reorder_by_shortest_traverse(thick_polylines_out);
    }
    else {
        Polylines polylines;
        this->_fill_surface_single(params, thickness_layers, direction, expolygon, polylines);
        append(thick_polylines_out, to_thick_polylines(std::move(polylines), min_spacing));
    }
}

} // namespace Slic3r
