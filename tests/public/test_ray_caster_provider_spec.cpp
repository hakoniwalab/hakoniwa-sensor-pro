// The ray caster provider of the "hakoniwa" implementation, through the public entry point only
// (hakoniwa-sensor-adapter docs/spec/ray-caster-provider.md). The test writes its own MuJoCo worlds
// and compares the provider's hits with MuJoCo's own mj_ray.
#include <gtest/gtest.h>

#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "hakoniwa/sensor_adapter/ray_caster_provider.hpp"

namespace sa = hakoniwa::sensor_adapter;

HAKO_RAY_CASTER_PROVIDER_DECLARE(hakoniwa);

namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kMaxDistance = 50.0;
// Distances agree with mj_ray to within this; hit or no hit, geom and normal agree as below.
constexpr double kDistanceTolerance = 1e-12;
constexpr double kNormalTolerance = 1e-9;

struct Model {
    mjModel* m{nullptr};
    mjData* d{nullptr};
    Model() = default;
    Model(const Model&) = delete;
    Model& operator=(const Model&) = delete;
    ~Model()
    {
        if (d != nullptr) mj_deleteData(d);
        if (m != nullptr) mj_deleteModel(m);
    }
};

std::unique_ptr<Model> load(const std::string& name, const std::string& xml)
{
    const std::string path = ::testing::TempDir() + "/public_ray_caster_" + name + ".xml";
    std::ofstream(path) << xml;
    char error[1000] = "";
    auto model = std::make_unique<Model>();
    model->m = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
    EXPECT_NE(model->m, nullptr) << error;
    if (model->m == nullptr) return nullptr;
    model->d = mj_makeData(model->m);
    mj_forward(model->m, model->d);
    return model;
}

const sa::RayCasterProvider* provider()
{
    return HAKO_RAY_CASTER_PROVIDER_ENTRY(hakoniwa)();
}

sa::RayCastWorldSetup setup_for(const Model& model, std::uint32_t threads = 0)
{
    sa::RayCastWorldSetup setup;
    setup.physics = sa::RayCastPhysics::kMujoco;
    setup.physics_version = mjVERSION_HEADER;
    setup.model = model.m;
    setup.data = model.d;
    setup.threads = threads;
    return setup;
}

std::unique_ptr<sa::IRayCastWorld> make_world(const Model& model, std::uint32_t threads = 0)
{
    std::string error;
    auto world = provider()->create_world(setup_for(model, threads), error);
    EXPECT_NE(world, nullptr) << error;
    if (world != nullptr) {
        EXPECT_TRUE(world->begin_step(error)) << error;
    }
    return world;
}

std::unique_ptr<sa::IRayCaster> make_caster(sa::IRayCastWorld& world, const std::string& body,
                                            const std::string& exclude_root = "")
{
    sa::RayCasterMount mount;
    mount.body = body;
    mount.exclude_root_body = exclude_root;
    std::string error;
    auto caster = world.create_caster(mount, error);
    EXPECT_NE(caster, nullptr) << error;
    return caster;
}

// Directions over the whole sphere: rows of elevation, columns of azimuth.
std::vector<sa::Ray> sphere_rays(int rows, int columns)
{
    std::vector<sa::Ray> rays;
    for (int r = 0; r < rows; ++r) {
        const double elevation = -kPi / 2 + kPi * (r + 0.5) / rows;
        for (int c = 0; c < columns; ++c) {
            const double azimuth = 2 * kPi * (c + 0.37) / columns;
            sa::Ray ray;
            ray.direction = {std::cos(elevation) * std::cos(azimuth), std::cos(elevation) * std::sin(azimuth),
                             std::sin(elevation)};
            rays.push_back(ray);
        }
    }
    return rays;
}

std::vector<sa::RayHit> cast(sa::IRayCaster& caster, const std::vector<sa::Ray>& rays,
                             double max_distance = kMaxDistance)
{
    std::vector<sa::RayHit> hits(rays.size());
    std::string error;
    EXPECT_TRUE(caster.cast(rays.data(), rays.size(), max_distance, hits.data(), error)) << error;
    return hits;
}

sa::RayHit cast_one(sa::IRayCaster& caster, sa::Vector3 direction, double max_distance = kMaxDistance)
{
    sa::Ray ray;
    ray.direction = direction;
    return cast(caster, {ray}, max_distance).front();
}

// A world of every primitive, a mesh and a height field around a probe body with no geoms of its own.
// The probe sits at (0, 0, 1) with the world's axes, so sensor axes and world axes are the same.
const char* kMixedWorld = R"(
<mujoco>
  <asset>
    <mesh name="tetra" vertex="0 0 0  1 0 0  0 1 0  0 0 1"/>
    <hfield name="terrain" nrow="4" ncol="5" size="3 2 0.6 0.1"
            elevation="0 0.2 0.5 0.3 0  0.1 0.4 0.9 0.4 0.1  0 0.3 0.7 0.2 0  0 0.1 0.2 0.1 0"/>
  </asset>
  <worldbody>
    <geom name="floor" type="plane" size="20 20 0.1"/>
    <geom name="wall_north" type="box" pos="8 0 2" size="0.2 6 2"/>
    <geom name="ball" type="sphere" pos="2 1.5 1.2" size="0.4"/>
    <geom name="pillar" type="cylinder" pos="-2 2 1" size="0.3 1"/>
    <geom name="pill" type="capsule" pos="-2 -2 1.3" size="0.2 0.5" euler="30 20 0"/>
    <geom name="egg" type="ellipsoid" pos="0 -3 1" size="0.6 0.3 0.4"/>
    <geom name="block" type="box" pos="3 -2 0.5" size="0.4 0.3 0.5" euler="0 0 25"/>
    <geom name="tetra" type="mesh" mesh="tetra" pos="-4 0 0.2" euler="10 20 30"/>
    <geom name="terrain" type="hfield" hfield="terrain" pos="0 6 0"/>
    <geom name="roof" type="box" pos="0 0 6" size="10 10 0.1"/>
    <body name="probe" pos="0 0 1"/>
    <body name="second_probe" pos="1 -1 2.5"/>
    <body name="cart" pos="-6 -6 0.5">
      <freejoint/>
      <geom type="box" size="0.5 0.5 0.3"/>
    </body>
  </worldbody>
</mujoco>
)";

}  // namespace

// [RCP-001] [RCP-010] The entry point returns the provider of this version, named after the entry point.
TEST(RayCasterProviderSpec, EntryPointAndVersion)
{
    const auto* p = provider();
    ASSERT_NE(p, nullptr);
    EXPECT_EQ(p->version, sa::kRayCasterProviderVersion);
    EXPECT_EQ(p->version, 2u);
    ASSERT_NE(p->name, nullptr);
    EXPECT_STREQ(p->name, "hakoniwa");
    EXPECT_NE(p->create_world, nullptr);
}

// [RCP-070] A world it cannot serve exactly is refused with an error: another engine version.
TEST(RayCasterProviderSpec, RefusesAnotherEngineVersion)
{
    auto model = load("version", kMixedWorld);
    ASSERT_NE(model, nullptr);
    auto setup = setup_for(*model);
    setup.physics_version = mjVERSION_HEADER + 1;
    std::string error;
    EXPECT_EQ(provider()->create_world(setup, error), nullptr);
    EXPECT_FALSE(error.empty());
}

// [RCP-060] No caster for a mount body that does not exist, or that is the world.
TEST(RayCasterProviderSpec, RefusesUnknownOrWorldMount)
{
    auto model = load("mount", kMixedWorld);
    ASSERT_NE(model, nullptr);
    auto world = make_world(*model);
    ASSERT_NE(world, nullptr);
    for (const char* body : {"no_such_body", "world"}) {
        sa::RayCasterMount mount;
        mount.body = body;
        std::string error;
        EXPECT_EQ(world->create_caster(mount, error), nullptr) << body;
        EXPECT_FALSE(error.empty()) << body;
    }
    sa::RayCasterMount mount;
    mount.body = "probe";
    mount.exclude_root_body = "no_such_body";
    std::string error;
    EXPECT_EQ(world->create_caster(mount, error), nullptr);
    EXPECT_FALSE(error.empty());
}

// [RCP-020] [RCP-100] [RCP-150] Over the whole sphere of directions, the hits are those of mj_ray: the same hit or
// no hit and geom, the distance to within kDistanceTolerance and the normal (sensor axes = world axes).
TEST(RayCasterProviderSpec, SameHitsAsMjRay)
{
    auto model = load("mixed", kMixedWorld);
    ASSERT_NE(model, nullptr);
    auto world = make_world(*model);
    ASSERT_NE(world, nullptr);
    auto caster = make_caster(*world, "probe");
    ASSERT_NE(caster, nullptr);

    const auto rays = sphere_rays(90, 180);
    const auto hits = cast(*caster, rays);
    const int probe = mj_name2id(model->m, mjOBJ_BODY, "probe");
    const mjtNum start[3] = {0, 0, 1};
    int hit_count = 0;
    double max_difference = 0;
    for (std::size_t i = 0; i < rays.size(); ++i) {
        const mjtNum direction[3] = {rays[i].direction.x, rays[i].direction.y, rays[i].direction.z};
        int geom = -1;
        mjtNum normal[3] = {0, 0, 0};
        const mjtNum distance = mj_ray(model->m, model->d, start, direction, nullptr, 1, probe, &geom, normal);
        const bool expected = geom >= 0 && distance <= kMaxDistance;
        ASSERT_EQ(hits[i].hit, expected) << "ray " << i;
        if (!expected) {
            EXPECT_EQ(hits[i].object_id, -1) << "ray " << i;
            continue;
        }
        ++hit_count;
        EXPECT_EQ(hits[i].object_id, geom) << "ray " << i;
        EXPECT_NEAR(hits[i].distance, distance, kDistanceTolerance) << "ray " << i;
        max_difference = std::max(max_difference, std::fabs(hits[i].distance - distance));
        EXPECT_NEAR(hits[i].normal.x, normal[0], kNormalTolerance) << "ray " << i;
        EXPECT_NEAR(hits[i].normal.y, normal[1], kNormalTolerance) << "ray " << i;
        EXPECT_NEAR(hits[i].normal.z, normal[2], kNormalTolerance) << "ray " << i;
    }
    // The floor and the roof catch most rays (near-horizontal rays past the roof's edge hit nothing),
    // so the comparison is not an empty one.
    EXPECT_GT(hit_count, static_cast<int>(rays.size() * 8 / 10));
    std::printf("hits %d of %zu, largest distance difference from mj_ray %.3g m\n", hit_count, rays.size(),
                max_difference);
}

// [RCP-040] One world serves every sensor of the physics world: two casters of one world, at two mounts,
// each give the hits of mj_ray from their own pose.
TEST(RayCasterProviderSpec, OneWorldServesEverySensor)
{
    auto model = load("shared", kMixedWorld);
    ASSERT_NE(model, nullptr);
    auto world = make_world(*model);
    ASSERT_NE(world, nullptr);
    const auto rays = sphere_rays(30, 60);
    struct Probe { const char* body; mjtNum start[3]; };
    const Probe probes[] = {{"probe", {0, 0, 1}}, {"second_probe", {1, -1, 2.5}}};
    std::vector<std::unique_ptr<sa::IRayCaster>> casters;
    for (const auto& probe : probes) {
        casters.push_back(make_caster(*world, probe.body));
        ASSERT_NE(casters.back(), nullptr) << probe.body;
    }
    for (std::size_t k = 0; k < casters.size(); ++k) {
        const auto hits = cast(*casters[k], rays);
        const int body = mj_name2id(model->m, mjOBJ_BODY, probes[k].body);
        for (std::size_t i = 0; i < rays.size(); ++i) {
            const mjtNum direction[3] = {rays[i].direction.x, rays[i].direction.y, rays[i].direction.z};
            int geom = -1;
            mjtNum normal[3] = {0, 0, 0};
            const mjtNum distance =
                mj_ray(model->m, model->d, probes[k].start, direction, nullptr, 1, body, &geom, normal);
            const bool expected = geom >= 0 && distance <= kMaxDistance;
            ASSERT_EQ(hits[i].hit, expected) << probes[k].body << " ray " << i;
            if (expected) {
                EXPECT_EQ(hits[i].object_id, geom) << probes[k].body << " ray " << i;
                EXPECT_NEAR(hits[i].distance, distance, kDistanceTolerance) << probes[k].body << " ray " << i;
            }
        }
    }
}

// [RCP-150] Beyond max_distance there is no hit.
TEST(RayCasterProviderSpec, NoHitBeyondMaxDistance)
{
    auto model = load("max", kMixedWorld);
    ASSERT_NE(model, nullptr);
    auto world = make_world(*model);
    ASSERT_NE(world, nullptr);
    auto caster = make_caster(*world, "probe");
    ASSERT_NE(caster, nullptr);
    // Straight down, the floor is 1 m away.
    const auto near = cast_one(*caster, {0, 0, -1}, 1.5);
    ASSERT_TRUE(near.hit);
    EXPECT_NEAR(near.distance, 1.0, 1e-12);
    EXPECT_EQ(near.object_id, mj_name2id(model->m, mjOBJ_GEOM, "floor"));
    const auto far = cast_one(*caster, {0, 0, -1}, 0.5);
    EXPECT_FALSE(far.hit);
    EXPECT_EQ(far.object_id, -1);
}

// [RCP-110] [RCP-120] Visual-only geoms are hit; transparent geoms (geom alpha 0, or material alpha 0) are not.
TEST(RayCasterProviderSpec, VisualOnlyHitTransparentNot)
{
    auto model = load("visibility", R"(
<mujoco>
  <asset><material name="clear" rgba="1 1 1 0"/></asset>
  <worldbody>
    <geom name="visual" type="box" pos="2 0 0" size="0.1 1 1" contype="0" conaffinity="0" group="3"/>
    <geom name="clear_geom" type="box" pos="0 2 0" size="1 0.1 1" rgba="1 0 0 0"/>
    <geom name="clear_material" type="box" pos="0 -2 0" size="1 0.1 1" material="clear"/>
    <geom name="behind" type="box" pos="0 0 0" size="5 5 5" contype="0" conaffinity="0" rgba="1 1 1 0"/>
    <geom name="back_y" type="box" pos="0 4 0" size="1 0.1 1"/>
    <geom name="back_minus_y" type="box" pos="0 -4 0" size="1 0.1 1"/>
    <body name="probe"/>
  </worldbody>
</mujoco>
)");
    ASSERT_NE(model, nullptr);
    auto world = make_world(*model);
    ASSERT_NE(world, nullptr);
    auto caster = make_caster(*world, "probe");
    ASSERT_NE(caster, nullptr);
    const auto id = [&](const char* name) { return mj_name2id(model->m, mjOBJ_GEOM, name); };

    const auto visual = cast_one(*caster, {1, 0, 0});
    ASSERT_TRUE(visual.hit);
    EXPECT_EQ(visual.object_id, id("visual"));
    EXPECT_NEAR(visual.distance, 1.9, 1e-12);
    const auto through_geom = cast_one(*caster, {0, 1, 0});
    ASSERT_TRUE(through_geom.hit);
    EXPECT_EQ(through_geom.object_id, id("back_y"));
    const auto through_material = cast_one(*caster, {0, -1, 0});
    ASSERT_TRUE(through_material.hit);
    EXPECT_EQ(through_material.object_id, id("back_minus_y"));
}

// [RCP-030] [RCP-130] The mount body's subtree is never hit; exclude_root_body adds that body's subtree.
TEST(RayCasterProviderSpec, ExcludedSubtrees)
{
    auto model = load("exclude", R"(
<mujoco>
  <worldbody>
    <geom name="wall" type="box" pos="5 0 0" size="0.1 2 2"/>
    <body name="vehicle">
      <geom name="nose" type="box" pos="1 0 0" size="0.1 0.5 0.5"/>
      <body name="mast">
        <geom name="mast_rod" type="box" pos="0.5 0 0" size="0.05 0.2 0.2"/>
        <body name="sensor">
          <geom name="housing" type="sphere" size="0.05"/>
          <body name="cover"><geom name="cover_plate" type="box" pos="0.2 0 0" size="0.02 0.1 0.1"/></body>
        </body>
      </body>
    </body>
  </worldbody>
</mujoco>
)");
    ASSERT_NE(model, nullptr);
    auto world = make_world(*model);
    ASSERT_NE(world, nullptr);
    const auto id = [&](const char* name) { return mj_name2id(model->m, mjOBJ_GEOM, name); };

    // The sensor's own subtree (housing, cover) is skipped; the mast in front of it is hit.
    auto own = make_caster(*world, "sensor");
    ASSERT_NE(own, nullptr);
    const auto first = cast_one(*own, {1, 0, 0});
    ASSERT_TRUE(first.hit);
    EXPECT_EQ(first.object_id, id("mast_rod"));
    // With the vehicle excluded, nothing of the vehicle is hit, only the wall.
    auto vehicle = make_caster(*world, "sensor", "vehicle");
    ASSERT_NE(vehicle, nullptr);
    const auto wall = cast_one(*vehicle, {1, 0, 0});
    ASSERT_TRUE(wall.hit);
    EXPECT_EQ(wall.object_id, id("wall"));
    EXPECT_NEAR(wall.distance, 4.9, 1e-12);
}

// [RCP-140] Of geoms hit at the same distance, the one with the smaller geom index is reported.
TEST(RayCasterProviderSpec, TieGoesToSmallerGeomIndex)
{
    auto model = load("tie", R"(
<mujoco>
  <worldbody>
    <geom name="first" type="box" pos="3 0 0" size="0.5 1 1"/>
    <geom name="second" type="box" pos="3 0 0" size="0.5 1 1"/>
    <body name="probe"/>
  </worldbody>
</mujoco>
)");
    ASSERT_NE(model, nullptr);
    auto world = make_world(*model);
    ASSERT_NE(world, nullptr);
    auto caster = make_caster(*world, "probe");
    ASSERT_NE(caster, nullptr);
    const auto hit = cast_one(*caster, {1, 0, 0});
    ASSERT_TRUE(hit.hit);
    EXPECT_EQ(hit.object_id, mj_name2id(model->m, mjOBJ_GEOM, "first"));
    EXPECT_NEAR(hit.distance, 2.5, 1e-12);
}

// [RCP-080] The hits do not depend on the number of threads: 1, 4 and the provider's choice give the
// same hits bit for bit.
TEST(RayCasterProviderSpec, HitsDoNotDependOnThreads)
{
    auto model = load("threads", kMixedWorld);
    ASSERT_NE(model, nullptr);
    const auto rays = sphere_rays(128, 360);
    std::vector<std::vector<sa::RayHit>> results;
    for (std::uint32_t threads : {1u, 4u, 0u}) {
        auto world = make_world(*model, threads);
        ASSERT_NE(world, nullptr) << threads;
        auto caster = make_caster(*world, "probe");
        ASSERT_NE(caster, nullptr) << threads;
        results.push_back(cast(*caster, rays));
    }
    for (std::size_t k = 1; k < results.size(); ++k) {
        for (std::size_t i = 0; i < rays.size(); ++i) {
            const auto& a = results[0][i];
            const auto& b = results[k][i];
            ASSERT_EQ(a.hit, b.hit) << "ray " << i;
            ASSERT_EQ(a.object_id, b.object_id) << "ray " << i;
            ASSERT_EQ(std::memcmp(&a.distance, &b.distance, sizeof(double)), 0) << "ray " << i;
            ASSERT_EQ(std::memcmp(&a.normal, &b.normal, sizeof(a.normal)), 0) << "ray " << i;
        }
    }
}

// [RCP-050] [RCP-100] Rays start at the pose of the last physics step: a moving body is hit where it is
// after the step that begin_step follows.
TEST(RayCasterProviderSpec, MovingBodyAtTheLastStep)
{
    auto model = load("moving", R"(
<mujoco>
  <option gravity="0 0 0"/>
  <worldbody>
    <body name="probe"/>
    <body name="target" pos="3 0 0">
      <joint name="slide" type="slide" axis="1 0 0"/>
      <geom name="plate" type="box" size="0.1 1 1"/>
    </body>
  </worldbody>
</mujoco>
)");
    ASSERT_NE(model, nullptr);
    auto world = make_world(*model);
    ASSERT_NE(world, nullptr);
    auto caster = make_caster(*world, "probe");
    ASSERT_NE(caster, nullptr);
    const auto before = cast_one(*caster, {1, 0, 0});
    ASSERT_TRUE(before.hit);
    EXPECT_NEAR(before.distance, 2.9, 1e-12);

    model->d->qpos[0] = 1.5;
    mj_forward(model->m, model->d);
    std::string error;
    ASSERT_TRUE(world->begin_step(error)) << error;
    const auto after = cast_one(*caster, {1, 0, 0});
    ASSERT_TRUE(after.hit);
    EXPECT_NEAR(after.distance, 4.4, 1e-12);
}

// [RCP-160] cast reads model and data and writes neither, not even the data stack.
TEST(RayCasterProviderSpec, CastWritesNeitherModelNorData)
{
    auto model = load("readonly", kMixedWorld);
    ASSERT_NE(model, nullptr);
    auto world = make_world(*model);
    ASSERT_NE(world, nullptr);
    auto caster = make_caster(*world, "probe");
    ASSERT_NE(caster, nullptr);
    const std::vector<mjtNum> xpos(model->d->xpos, model->d->xpos + 3 * model->m->nbody);
    const std::vector<mjtNum> geom_xpos(model->d->geom_xpos, model->d->geom_xpos + 3 * model->m->ngeom);
    const std::vector<mjtNum> geom_size(model->m->geom_size, model->m->geom_size + 3 * model->m->ngeom);
    const auto pstack = model->d->pstack;
    const auto pbase = model->d->pbase;
    cast(*caster, sphere_rays(32, 64));
    EXPECT_EQ(model->d->pstack, pstack);
    EXPECT_EQ(model->d->pbase, pbase);
    EXPECT_EQ(std::memcmp(xpos.data(), model->d->xpos, xpos.size() * sizeof(mjtNum)), 0);
    EXPECT_EQ(std::memcmp(geom_xpos.data(), model->d->geom_xpos, geom_xpos.size() * sizeof(mjtNum)), 0);
    EXPECT_EQ(std::memcmp(geom_size.data(), model->m->geom_size, geom_size.size() * sizeof(mjtNum)), 0);
}
