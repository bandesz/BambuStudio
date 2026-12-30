#ifndef slic3r_GUI_SelectionDrag_hpp_
#define slic3r_GUI_SelectionDrag_hpp_

#include "Selection.hpp"
#include "libslic3r/Line.hpp"
#include <igl/ray_box_intersect.h>

namespace Slic3r::GUI {

struct SelectionDrag
{
    int volume_idx;
    Vec3d start;
};

// Decide whether the current selection owns the drag before a click can replace it.
inline std::optional<SelectionDrag> selection_drag_target(const Selection &selection, int hovered_idx,
                                                         const std::optional<Vec3d> &surface_hit, const Linef3 &ray)
{
    if (selection.volumes_count() < 2 || selection.is_any_connector())
        return std::nullopt;

    // All volumes of a selected instance, including modifiers, move together.
    // Only a multi-selection also captures gaps and unrelated objects inside its box.
    const bool on_selection = hovered_idx >= 0 && selection.contains_volume(hovered_idx);
    if (!on_selection && selection.is_instance_mode() && selection.is_from_single_instance())
        return std::nullopt;

    if (on_selection && surface_hit)
        return SelectionDrag{hovered_idx, *surface_hit};

    // Over a gap or an unrelated object, use the visible face of the selection box.
    const BoundingBoxf3 &box = selection.get_bounding_box();
    const Vec3d direction = ray.vector();
    double near_t, far_t;
    if (!igl::ray_box_intersect(ray.a, direction, Eigen::AlignedBox3d(box.min, box.max), 0., 1., near_t, far_t))
        return std::nullopt;

    return SelectionDrag{static_cast<int>(*selection.get_volume_idxs().begin()), ray.a + std::max(0., near_t) * direction};
}

} // namespace Slic3r::GUI

#endif
