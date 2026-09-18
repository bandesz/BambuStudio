#include "InsetStart.hpp"

#include "libslic3r.h"
#include "ClipperUtils.hpp"
#include "Line.hpp"

#include <cmath>
#include <limits>

namespace Slic3r {

static Vec2d inward_unit_normal(const ExPolygon &island, const Point &p)
{
    double best_dist2 = std::numeric_limits<double>::max();
    Vec2d  normal     = Vec2d::Zero();

    auto consider = [&](const Polygon &poly) {
        for (const Line &line : poly.lines()) {
            Point closest;
            const double d2 = line.distance_to_squared(p, &closest);
            if (d2 > best_dist2)
                continue;
            Vec2d dxy = (line.b - line.a).cast<double>();
            const double len2 = dxy.squaredNorm();
            if (len2 < 1.0)
                continue;
            dxy /= std::sqrt(len2);
            // Left of a directed edge is the ExPolygon interior (CCW contour, CW holes).
            best_dist2 = d2;
            normal     = Vec2d(-dxy.y(), dxy.x());
        }
    };

    consider(island.contour);
    for (const Polygon &hole : island.holes)
        consider(hole);

    return normal;
}

Polyline make_inset_lead_in(
    const ExPolygon &island,
    const Point     &wall_start,
    coord_t          line_width,
    coord_t          preferred_inset)
{
    if (line_width <= 0 || preferred_inset <= 0 || island.empty())
        return {};

    // One-line-thick parts collapse when shrunk by half a line from every boundary.
    if (offset_ex(island, -float(line_width) * 0.5f).empty())
        return {};

    const Vec2d n = inward_unit_normal(island, wall_start);
    if (n.squaredNorm() < 0.25)
        return {};

    // Clip the entire ray. Point samples can step across a narrow hole and
    // resume inside the part on the far side.
    const double reach = double(preferred_inset) + 0.5 * line_width;
    const Point end = wall_start + Point(coord_t(std::lround(n.x() * reach)), coord_t(std::lround(n.y() * reach)));
    double last_inside = 0.;
    for (const Polyline &segment : intersection_pl(Polyline(wall_start, end), island)) {
        if (segment.first_point() == wall_start || segment.last_point() == wall_start) {
            last_inside = segment.length();
            break;
        }
    }

    const double inset = std::min(double(preferred_inset), last_inside - double(line_width) * 0.5);
    if (inset < double(line_width) * 0.5)
        return {};

    const Point inner = wall_start + Point(coord_t(std::round(n.x() * inset)), coord_t(std::round(n.y() * inset)));
    if (!island.contains(inner) || inner == wall_start)
        return {};

    Polyline lead;
    lead.append(inner);
    lead.append(wall_start);
    return lead;
}

Polygons inset_start_exclusion(const Polyline &lead, coord_t line_width)
{
    if (lead.size() < 2 || line_width <= 0)
        return {};
    return offset(lead, float(line_width) * 0.5f + float(SCALED_EPSILON));
}

Polylines clip_against_inset_start(const Polyline &subject, const Polygons &exclusion)
{
    if (subject.size() < 2)
        return {};
    if (exclusion.empty())
        return {subject};
    // Clipper may reverse or reorder open paths. Clip candidate segments
    // individually and reconnect adjacent pieces in the input direction.
    const BoundingBox bounds = get_extents(exclusion);
    Polylines result;
    auto append_segment = [&](const Point &a, const Point &b) {
        if (a == b)
            return;
        if (!result.empty() && result.back().last_point() == a)
            result.back().append(b);
        else
            result.emplace_back(a, b);
    };
    for (size_t i = 1; i < subject.size(); ++i) {
        const Point &a = subject.points[i - 1];
        const Point &b = subject.points[i];
        if (!bounds.overlap(BoundingBox(a.cwiseMin(b), a.cwiseMax(b)))) {
            append_segment(a, b);
            continue;
        }
        Polylines parts = diff_pl(Polyline(a, b), exclusion);
        auto distance2 = [&](const Point &p) { return (p - a).cast<double>().squaredNorm(); };
        for (Polyline &part : parts)
            if (distance2(part.first_point()) > distance2(part.last_point()))
                part.reverse();
        std::sort(parts.begin(), parts.end(), [&](const Polyline &lhs, const Polyline &rhs) {
            return distance2(lhs.first_point()) < distance2(rhs.first_point());
        });
        for (const Polyline &part : parts)
            append_segment(part.first_point(), part.last_point());
    }
    return result;
}

} // namespace Slic3r
