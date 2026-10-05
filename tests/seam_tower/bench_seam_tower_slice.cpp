// Hidden from the default suite. Run:
//   seam_tower_tests "[benchmark]" -s
//
// Times the slice button's two stages (Print::process and export_gcode) with
// seam towers off and on. export_gcode includes seam placement and seam-tower
// planning. placer_ms and planner_ms are a second measurement of those two
// steps on the already sliced print, so slice_ms is process_ms + export_ms
// and is not the sum of every column.

#include <catch2/catch.hpp>

#include "libslic3r/Config.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/GCode/SeamPlacer.hpp"
#include "libslic3r/GCode/SeamTowerPlanner.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Format/STL.hpp"
#include "libslic3r/Preset.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/Utils.hpp"

#include <algorithm>
#include <chrono>
#include <sstream>
#include <string>
#include <vector>

#include <boost/filesystem.hpp>
#include <boost/nowide/cstdio.hpp>

using namespace Slic3r;

namespace {

struct Scenario
{
    const char *name;
    int         objects;
    double      size_xy;
    double      height;
    int         hole_grid;
};

struct Timings
{
    double process_ms     = 0;
    double placer_ms      = 0;
    double planner_ms     = 0;
    double export_ms      = 0;
    int    layers         = 0;
    int    mid_perimeters = 0;
    int    tower_layers   = 0;
    int    warnings       = 0;
    int    support_layers = 0;
    long long gcode_bytes = 0;
};

static double elapsed_ms(std::chrono::steady_clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

static int count_loops(const ExtrusionEntity *entity)
{
    if (entity == nullptr)
        return 0;
    if (entity->is_loop())
        return 1;
    if (!entity->is_collection())
        return 0;
    int n = 0;
    for (const ExtrusionEntity *child : static_cast<const ExtrusionEntityCollection *>(entity)->entities)
        n += count_loops(child);
    return n;
}

static int mid_layer_perimeters(const PrintObject &object)
{
    if (object.layer_count() == 0)
        return 0;
    const Layer *layer = object.get_layer(int(object.layer_count() / 2));
    int          n     = 0;
    for (const LayerRegion *region : layer->regions())
        for (const ExtrusionEntity *entity : region->perimeters.entities)
            n += count_loops(entity);
    return n;
}

static DynamicPrintConfig bench_config(bool seam_tower)
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        {"printable_area", "0x0,200x0,200x200,0x200"},
        {"printable_height", 200},
        {"layer_height", 0.2},
        {"first_layer_height", 0.2},
        {"first_layer_extrusion_width", 0},
        {"initial_layer_print_height", 0.2},
        {"wall_loops", 2},
        {"sparse_infill_density", 0},
        {"gcode_comments", false},
        {"start_gcode", ""},
        {"seam_position", "aligned"},
        {"first_layer_inset_start", 0},
        {"skirt_loops", 0},
        {"brim_width", 0},
        {"line_width", 0.4},
        {"enable_support", 0},
        {"enable_prime_tower", 0},
        {"seam_tower", seam_tower ? 1 : 0},
    });
    return config;
}

// add_volume centers the mesh and stores that center as the volume offset, so a
// cube of `size` occupies [0, size] on each axis. Holes are placed in that box.
static void add_plate(Model &model, Print &print, const Scenario &scenario, int index)
{
    ModelObject *object = model.add_object();
    object->name        = std::string(scenario.name) + "-" + std::to_string(index);
    object->add_volume(make_cube(scenario.size_xy, scenario.size_xy, scenario.height));
    if (scenario.hole_grid > 0) {
        const double margin = scenario.size_xy / double(scenario.hole_grid + 1);
        const double radius = std::min(1.5, margin * 0.35);
        for (int iy = 1; iy <= scenario.hole_grid; ++iy) {
            for (int ix = 1; ix <= scenario.hole_grid; ++ix) {
                ModelVolume *hole = object->add_volume(
                    make_cylinder(radius, scenario.height + 4., 2. * PI / 36.), ModelVolumeType::NEGATIVE_VOLUME);
                hole->set_offset(Vec3d(margin * ix, margin * iy, scenario.height / 2.));
            }
        }
    }
    object->add_instance();
    // 50 mm pitch keeps a 30 mm plate and its 2 mm tower clear of the next plate.
    const int    column = index % 3;
    const int    row    = index / 3;
    object->instances.front()->set_offset(Vec3d(20. + 50. * column, 20. + 50. * row, 0.));
    object->ensure_on_bed();
    print.auto_assign_extruders(object);
}

static Timings time_scenario(const Scenario &scenario, bool seam_tower)
{
    DynamicPrintConfig config = bench_config(seam_tower);
    Model              model;
    Print              print;
    for (int i = 0; i < scenario.objects; ++i)
        add_plate(model, print, scenario, i);
    print.apply(model, config);
    const StringObjectException valid = print.validate();
    REQUIRE(valid.string.empty());
    print.set_status_silent();

    Timings timings;
    auto    start = std::chrono::steady_clock::now();
    print.process();
    timings.process_ms = elapsed_ms(start);
    REQUIRE_FALSE(print.objects().empty());
    timings.layers         = int(print.objects().front()->layer_count());
    timings.mid_perimeters = mid_layer_perimeters(*print.objects().front());
    REQUIRE(timings.layers > 0);

    start = std::chrono::steady_clock::now();
    SeamPlacer placer;
    placer.init(print, []() {});
    timings.placer_ms = elapsed_ms(start);

    start = std::chrono::steady_clock::now();
    SeamTowerParams params;
    params.spiral_vase = print.config().spiral_mode.value;
    SeamTowerPlanner planner;
    planner.build(print, placer, params);
    timings.planner_ms = elapsed_ms(start);
    timings.warnings   = int(planner.warnings().size());
    for (const auto &kv : planner.layer_collections()) {
        if (!kv.second.empty())
            ++timings.tower_layers;
    }

    const boost::filesystem::path temp =
        boost::filesystem::temp_directory_path() / boost::filesystem::unique_path("seam-tower-bench-%%%%.gcode");
    start = std::chrono::steady_clock::now();
    print.export_gcode(temp.string(), nullptr, nullptr);
    timings.export_ms = elapsed_ms(start);
    if (boost::filesystem::exists(temp))
        timings.gcode_bytes = static_cast<long long>(boost::filesystem::file_size(temp));
    boost::nowide::remove(temp.string().c_str());
    return timings;
}

static std::string format_row(const Scenario &scenario, bool seam_tower, const Timings &timings)
{
    std::ostringstream out;
    out.setf(std::ios::fixed);
    out.precision(1);
    const double slice_ms = timings.process_ms + timings.export_ms;
    out << scenario.name << "  tower=" << (seam_tower ? "on " : "off")
        << "  process_ms=" << timings.process_ms
        << "  placer_ms=" << timings.placer_ms
        << "  planner_ms=" << timings.planner_ms
        << "  export_ms=" << timings.export_ms
        << "  slice_ms=" << slice_ms
        << "  layers=" << timings.layers
        << "  mid_perimeters=" << timings.mid_perimeters
        << "  tower_layers=" << timings.tower_layers
        << "  warnings=" << timings.warnings;
    return out.str();
}

} // namespace

TEST_CASE("Seam tower slice benchmark", "[.][SeamTower][benchmark]")
{
    const Scenario scenarios[] = {
        {"4 cubes 20mm", 4, 20., 20., 0},
        {"3 holed plates", 3, 30., 8., 3},
    };

    std::vector<std::string> rows;
    for (const Scenario &scenario : scenarios) {
        for (const bool seam_tower : {false, true}) {
            const Timings timings = time_scenario(scenario, seam_tower);
            if (seam_tower && scenario.hole_grid == 0)
                REQUIRE(timings.tower_layers > 0);
            if (scenario.hole_grid > 0)
                REQUIRE(timings.mid_perimeters > 10);
            rows.push_back(format_row(scenario, seam_tower, timings));
        }
    }

    for (const std::string &row : rows)
        WARN(row);
}

// The same two rails either share one layer bounding box spanning all the
// tiles or have separate boxes that miss every tile. Only the grouping changes.
static double time_tiles_between_rails(int grid, double height, bool joined)
{
    Model model;
    Print print;
    auto add_rail = [&]() {
        ModelObject *rail = model.add_object();
        rail->name = "rail";
        rail->add_instance()->set_offset(Vec3d(10., 10., 0.));
        rail->config.set("seam_tower", false);
        return rail;
    };
    ModelObject *left = add_rail();
    left->add_volume(make_cube(6., 180., height));
    ModelObject *right = joined ? left : add_rail();
    right->add_volume(make_cube(6., 180., height))->set_offset(Vec3d(175., 90., height / 2.));

    ModelObject *tiles = model.add_object();
    tiles->name = "tiles";
    const double pitch = 160. / grid;
    const double start = grid == 8 ? 24. : 20.;
    tiles->add_volume(make_cube(pitch / 2., pitch / 2., 2.));
    for (int i = 0; i < grid; ++i)
        for (int j = 0; j < grid; ++j)
            tiles->add_instance()->set_offset(Vec3d(start + pitch * i, start + pitch * j, 0.));
    for (ModelObject *object : model.objects) {
        object->ensure_on_bed();
        print.auto_assign_extruders(object);
    }
    print.apply(model, bench_config(true));
    REQUIRE(print.validate().string.empty());
    REQUIRE(print.objects().size() == (joined ? 2u : 3u));
    REQUIRE(print.num_object_instances() == unsigned(grid * grid) + (joined ? 1u : 2u));
    print.set_status_silent();
    print.process();
    SeamPlacer placer;
    placer.init(print, []() {});

    std::vector<double> times;
    for (int run = 0; run < 3; ++run) {
        SeamTowerPlanner planner;
        const auto start_time = std::chrono::steady_clock::now();
        planner.build(print, placer, SeamTowerParams{});
        times.push_back(elapsed_ms(start_time));
        REQUIRE(planner.warnings().empty());
        REQUIRE(planner.layer_collections().size() == 10);
    }
    std::sort(times.begin(), times.end());
    return times[1];
}

TEST_CASE("Seam tower planning between tall rails", "[.][SeamTower][benchmark]")
{
    for (const int grid : {8, 16}) {
        const double height = grid == 8 ? 100. : 180.;
        const double separate_ms = time_tiles_between_rails(grid, height, false);
        const double joined_ms   = time_tiles_between_rails(grid, height, true);
        WARN(grid * grid << " tiles  separate_ms=" << separate_ms << "  joined_ms=" << joined_ms);
        // Allow for timer noise when both medians are below a millisecond.
        CHECK(joined_ms < 2. * separate_ms + 1.);
    }
}

// Optional mesh extracted from seam_tower_issue.3mf (the organizer that stalls).
// Not part of the suite; the test skips when the STL is absent.
static boost::filesystem::path issue_stl_path()
{
    const boost::filesystem::path candidates[] = {
        "/tmp/seam_tower_issue_part.stl",
        "seam_tower_issue_part.stl",
        boost::filesystem::path(TEST_DATA_DIR) / "seam_tower_issue_part.stl",
    };
    for (const boost::filesystem::path &path : candidates)
        if (boost::filesystem::exists(path))
            return path;
    return {};
}

static void space_copies(Model &model, int copies)
{
    if (copies <= 1 || model.objects.empty())
        return;
    ModelObject       *src   = model.objects.front();
    if (src->instances.empty())
        src->add_instance();
    const BoundingBoxf3 box   = src->instance_bounding_box(0, true);
    const double        pitch = box.size().x() + 15.;
    const Vec3d         origin = src->instances.empty() ? Vec3d::Zero() : src->instances.front()->get_offset();
    for (int i = 1; i < copies; ++i) {
        ModelObject *copy = model.add_object(*src);
        if (!copy->instances.empty())
            copy->instances.front()->set_offset(origin + Vec3d(pitch * i, 0., 0.));
    }
}

static Timings time_model(Model &model, DynamicPrintConfig config, bool seam_tower)
{
    config.set("seam_tower", seam_tower);
    Print print;
    for (ModelObject *object : model.objects) {
        object->config.set("seam_tower", seam_tower);
        if (object->instances.empty())
            object->add_instance();
        print.auto_assign_extruders(object);
    }
    print.apply(model, config);
    const StringObjectException valid = print.validate();
    INFO(valid.string);
    REQUIRE(valid.string.empty());
    print.set_status_silent();

    Timings timings;
    auto    start = std::chrono::steady_clock::now();
    print.process();
    timings.process_ms = elapsed_ms(start);
    REQUIRE_FALSE(print.objects().empty());
    timings.layers         = int(print.objects().front()->layer_count());
    timings.mid_perimeters = mid_layer_perimeters(*print.objects().front());
    for (const PrintObject *object : print.objects())
        timings.support_layers += int(object->support_layer_count());
    REQUIRE(timings.layers > 0);

    start = std::chrono::steady_clock::now();
    SeamPlacer placer;
    placer.init(print, []() {});
    timings.placer_ms = elapsed_ms(start);

    start = std::chrono::steady_clock::now();
    SeamTowerParams params;
    params.spiral_vase = print.config().spiral_mode.value;
    SeamTowerPlanner planner;
    planner.build(print, placer, params);
    timings.planner_ms = elapsed_ms(start);
    timings.warnings   = int(planner.warnings().size());
    for (const auto &kv : planner.layer_collections()) {
        if (!kv.second.empty())
            ++timings.tower_layers;
    }

    const boost::filesystem::path temp =
        boost::filesystem::temp_directory_path() / boost::filesystem::unique_path("seam-tower-bench-%%%%.gcode");
    start = std::chrono::steady_clock::now();
    print.export_gcode(temp.string(), nullptr, nullptr);
    timings.export_ms = elapsed_ms(start);
    if (boost::filesystem::exists(temp))
        timings.gcode_bytes = static_cast<long long>(boost::filesystem::file_size(temp));
    boost::nowide::remove(temp.string().c_str());
    return timings;
}

TEST_CASE("Seam tower slice benchmark, issue model", "[.][SeamTower][benchmark]")
{
    const boost::filesystem::path path = issue_stl_path();
    if (path.empty()) {
        WARN("seam_tower_issue_part.stl not found; skipped");
        return;
    }

    Model loaded;
    REQUIRE(load_stl(path.string().c_str(), &loaded));
    loaded.add_default_instances();
    REQUIRE_FALSE(loaded.objects.empty());
    ModelObject *issue = loaded.objects.front();
    issue->name = "seam-tower-issue";
    issue->instances.front()->set_offset(Vec3d(110., 110., 0.));
    issue->ensure_on_bed();

    DynamicPrintConfig config = bench_config(false);

    for (const int copies : {1}) {
        for (const bool seam_tower : {false, true}) {
            Model model = loaded;
            space_copies(model, copies);
            const Timings timings = time_model(model, config, seam_tower);
            std::ostringstream row;
            row.setf(std::ios::fixed);
            row.precision(1);
            row << "issue 3mf x" << copies << "  tower=" << (seam_tower ? "on " : "off")
                << "  process_ms=" << timings.process_ms
                << "  placer_ms=" << timings.placer_ms
                << "  planner_ms=" << timings.planner_ms
                << "  export_ms=" << timings.export_ms
                << "  slice_ms=" << (timings.process_ms + timings.export_ms)
                << "  layers=" << timings.layers
                << "  mid_perimeters=" << timings.mid_perimeters
                << "  tower_layers=" << timings.tower_layers
                << "  warnings=" << timings.warnings
                << "  objects=" << model.objects.size();
            WARN(row.str());
        }
    }
}

static Model load_benchmark_project(const boost::filesystem::path &path, DynamicPrintConfig &config)
{
    ConfigSubstitutionContext substitutions(ForwardCompatibilitySubstitutionRule::EnableSilent);
    PlateDataPtrs plates;
    std::vector<Preset *> presets;
    ScopeGuard cleanup([&]() {
        release_PlateData_list(plates);
        for (Preset *preset : presets) {
            // The importer allocates substitutions separately from the preset.
            delete preset->loading_substitutions;
            delete preset;
        }
    });
    bool is_bbl = false;
    Semver version;
    const LoadStrategy strategy = LoadStrategy::LoadModel | LoadStrategy::LoadConfig | LoadStrategy::AddDefaultInstances;
    return Model::read_from_file(path.string(), &config, &substitutions, strategy, &plates, &presets, &is_bbl, &version);
}

// Real project: four Voronoi organizer bodies, seam towers already enabled.
// Hidden like the other benchmarks. Skips when Bottom.3mf is not next to the
// process working directory.
TEST_CASE("Seam tower slice benchmark, Bottom.3mf", "[.][SeamTower][benchmark]")
{
    const boost::filesystem::path candidates[] = {
        "Bottom.3mf",
        boost::filesystem::current_path() / "Bottom.3mf",
    };
    boost::filesystem::path path;
    for (const boost::filesystem::path &candidate : candidates)
        if (boost::filesystem::exists(candidate)) {
            path = candidate;
            break;
        }
    if (path.empty()) {
        WARN("Bottom.3mf not found; skipped");
        return;
    }

    set_temporary_dir(boost::filesystem::temp_directory_path().string());
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    Model loaded = load_benchmark_project(path, config);
    REQUIRE_FALSE(loaded.objects.empty());

    std::ostringstream loaded_row;
    loaded_row << "Bottom.3mf objects=" << loaded.objects.size()
               << " seam_tower=" << (config.opt_bool("seam_tower") ? 1 : 0)
               << " gap=" << config.opt_float("seam_tower_gap")
               << " depth=" << config.opt_float("seam_tower_depth")
               << " length=" << config.opt_float("seam_tower_length")
               << " support=" << (config.opt_bool("enable_support") ? 1 : 0)
               << " infill=" << config.opt_serialize("sparse_infill_density")
               << " prime_tower=" << (config.opt_bool("enable_prime_tower") ? 1 : 0);
    for (const ModelObject *object : loaded.objects) {
        size_t faces = 0;
        for (const ModelVolume *volume : object->volumes)
            faces += volume->mesh().facets_count();
        const Vec3d offset = object->instances.empty() ? Vec3d::Zero() : object->instances.front()->get_offset();
        loaded_row << " | " << object->name << " faces=" << faces
                   << " volumes=" << object->volumes.size()
                   << " at " << offset.x() << "," << offset.y();
    }
    WARN(loaded_row.str());

    for (const bool seam_tower : {false, true}) {
        Model model = loaded;
        const Timings timings = time_model(model, config, seam_tower);
        std::ostringstream row;
        row.setf(std::ios::fixed);
        row.precision(1);
        row << "Bottom.3mf  tower=" << (seam_tower ? "on " : "off")
            << "  process_ms=" << timings.process_ms
            << "  placer_ms=" << timings.placer_ms
            << "  planner_ms=" << timings.planner_ms
            << "  export_ms=" << timings.export_ms
            << "  slice_ms=" << (timings.process_ms + timings.export_ms)
            << "  layers=" << timings.layers
            << "  mid_perimeters=" << timings.mid_perimeters
            << "  tower_layers=" << timings.tower_layers
            << "  warnings=" << timings.warnings
            << "  objects=" << model.objects.size()
            << "  support_layers=" << timings.support_layers
            << "  gcode_bytes=" << timings.gcode_bytes;
        WARN(row.str());
    }
}
