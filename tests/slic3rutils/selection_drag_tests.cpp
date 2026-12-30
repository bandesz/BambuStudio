#include <catch2/catch.hpp>
#include "libslic3r/Model.hpp"
#include "slic3r/GUI/3DScene.hpp"
#include "slic3r/GUI/SelectionDrag.hpp"

using namespace Slic3r;
using namespace Slic3r::GUI;

TEST_CASE("Dragging a modifier keeps the selected object or group intact", "[SelectionDrag]")
{
    Model model;
    auto *first = model.add_object();
    first->add_volume(make_cube(10, 10, 10));
    first->add_volume(make_cube(5, 5, 5), ModelVolumeType::SUPPORT_BLOCKER);
    first->add_instance();
    auto *second = model.add_object();
    second->add_volume(make_cube(10, 10, 10));
    second->add_instance();

    GLVolume solid, modifier, other;
    solid.composite_id = {0, 0, 0};
    modifier.composite_id = {0, 1, 0};
    modifier.is_modifier = true;
    other.composite_id = {1, 0, 0};
    other.set_instance_offset(Vec3d(30, 0, 0));
    GLVolumePtrs volumes{&solid, &modifier, &other};
    for (auto *volume : volumes)
        volume->set_convex_hull(model.objects[volume->object_idx()]->volumes[volume->volume_idx()]->mesh());

    Selection selection;
    selection.set_model(&model);
    selection.set_volumes(&volumes);
    selection.add_volumes(Selection::Instance, {0, 1}, false);

    const auto ray = [](double x) { return Linef3(Vec3d(x, 0, 50), Vec3d(x, 0, -50)); };
    const Vec3d hit(0, 0, 2.5);
    REQUIRE(selection.is_single_full_instance());
    const auto object_drag = selection_drag_target(selection, 1, hit, ray(0));
    REQUIRE(object_drag);
    CHECK(object_drag->start.isApprox(hit));
    CHECK(object_drag->volume_idx == 1);
    CHECK_FALSE(selection_drag_target(selection, -1, std::nullopt, ray(0)));
    CHECK_FALSE(selection_drag_target(selection, 2, hit, ray(0)));

    selection.add_volumes(Selection::Instance, {2}, false);
    const auto drag = selection_drag_target(selection, 1, hit, ray(0));
    REQUIRE(drag);
    CHECK(drag->start.isApprox(hit));
    CHECK(selection.contains_volume(drag->volume_idx));

    const auto gap = selection_drag_target(selection, -1, std::nullopt, ray(15));
    REQUIRE(gap);
    CHECK(selection.contains_volume(gap->volume_idx));
    CHECK(gap->start.isApprox(Vec3d(15, 0, 5)));
    CHECK_FALSE(selection_drag_target(selection, -1, std::nullopt, ray(45)));
}
