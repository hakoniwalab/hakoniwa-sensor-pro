// The BVH ray caster gives, ray by ray, the hit of the mj_ray caster (MujocoRayCaster).
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <optional>
#include <cstring>
#include <iomanip>
#include <random>
#include <string>
#include <vector>

#include "hakoniwa/mujoco_sensors/mujoco_bvh_ray_caster.hpp"
#include "hakoniwa/mujoco_sensors/mujoco_ray_caster.hpp"

namespace sa = hakoniwa::sensor_adapter;
namespace ms = hakoniwa::mujoco_sensors;

// M_PI is not standard C++ (MSVC defines it only with _USE_MATH_DEFINES).
constexpr double kPi = 3.14159265358979323846;

namespace hakoniwa::mujoco_sensors {

struct MujocoBvhRayCasterTestAccess {
    static const auto& nodes(const MujocoBvhRayCaster& caster) { return caster.world_nodes_; }
    static const auto& geoms(const MujocoBvhRayCaster& caster) { return caster.world_geoms_; }
    static const auto& mesh_roots(const MujocoBvhRayCaster& caster) { return caster.mesh_roots_; }
    static const auto& height_fields(const MujocoBvhRayCaster& caster) { return caster.height_fields_; }
    static const auto& height_field_geoms(const MujocoBvhRayCaster& caster) { return caster.height_field_geoms_; }
    static mjtNum ray_hfield(const MujocoBvhRayCaster& caster, int geom, const mjtNum start[3],
                            const mjtNum dir[3], mjtNum limit, mjtNum normal[3])
    {
        return caster.ray_hfield(geom, start, dir, limit, normal);
    }
    static mjtNum ray_mesh(const MujocoBvhRayCaster& caster, int geom, const mjtNum start[3],
                          const mjtNum dir[3], mjtNum limit, mjtNum normal[3])
    {
        return caster.ray_mesh(geom, start, dir, limit, normal);
    }
};

}  // namespace hakoniwa::mujoco_sensors

namespace {

// Static geoms of every kind the BVH caster handles on the world body (box, sphere, capsule,
// cylinder, ellipsoid, mesh, height field), a plane floor, two identical boxes in one place
// (equal distances), a transparent box and a box with a transparent material in front of a
// wall, a moving body with a free joint, and a vehicle (the mount body with a child body).
const char* kWorld = R"(
<mujoco>
  <asset>
    <mesh name="tetra" vertex="0 0 0  1 0 0  0 1 0  0 0 1"/>
    <hfield name="bumps" nrow="3" ncol="3" size="2 2 0.5 0.1" elevation="0 1 0 1 0 1 0 1 0"/>
    <material name="clear" rgba="1 1 1 0"/>
  </asset>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 0.1"/>
    <geom name="box" type="box" pos="6 0 1" size="0.5 1 1"/>
    <geom name="sphere" type="sphere" pos="0 6 1" size="0.7"/>
    <geom name="capsule" type="capsule" pos="-6 0 1" size="0.3 0.8"/>
    <geom name="cylinder" type="cylinder" pos="0 -6 1" size="0.5 1"/>
    <geom name="ellipsoid" type="ellipsoid" pos="4 4 1" size="0.4 0.8 0.6"/>
    <geom name="mesh" type="mesh" mesh="tetra" pos="-4 4 0.5"/>
    <geom name="field" type="hfield" hfield="bumps" pos="-4 -4 0"/>
    <geom name="tie_a" type="box" pos="4.5 -3 1" size="0.5 0.5 0.5"/>
    <geom name="tie_b" type="box" pos="4.5 -3 1" size="0.5 0.5 0.5"/>
    <geom name="ghost" type="box" pos="-3 -1.5 1" size="0.2 0.5 0.5" rgba="1 0 0 0"/>
    <geom name="glass" type="box" pos="-3 1.5 1" size="0.2 0.5 0.5" material="clear"/>
    <geom name="wall" type="box" pos="-8 0 1" size="0.2 6 2"/>
    <geom name="rail" type="mesh" mesh="tetra" pos="2 -4 3" contype="0" conaffinity="0"/>
    <body name="mover" pos="3 -1 1">
      <freejoint/>
      <geom name="mover" type="box" size="0.4 0.4 0.4"/>
    </body>
    <body name="vehicle" pos="0 0 0.5">
      <freejoint/>
      <geom name="chassis" type="box" size="1 0.5 0.3"/>
      <body name="wheel" pos="0.8 0.6 -0.2">
        <geom name="wheel" type="cylinder" size="0.3 0.1" euler="90 0 0"/>
      </body>
    </body>
  </worldbody>
</mujoco>
)";

class World {
public:
    explicit World(const char* xml = kWorld)
    {
        char message[1000] = "";
        spec = mj_parseXMLString(xml, nullptr, message, sizeof(message));
        EXPECT_NE(spec, nullptr) << message;
        if (!spec) return;
        model = mj_compile(spec, nullptr);
        EXPECT_NE(model, nullptr) << mjs_getError(spec);
        if (!model) return;
        data = mj_makeData(model);
        mj_forward(model, data);
    }
    ~World()
    {
        if (data) mj_deleteData(data);
        if (model) mj_deleteModel(model);
        if (spec) mj_deleteSpec(spec);
    }
    int body(const char* name) const { return mj_name2id(model, mjOBJ_BODY, name); }
    int geom(const char* name) const { return mj_name2id(model, mjOBJ_GEOM, name); }

    mjSpec* spec{nullptr};
    mjModel* model{nullptr};
    mjData* data{nullptr};
};

// A fan from the mount: 72 azimuths x 13 elevations (-60..+60 deg).
std::vector<sa::Ray> fan()
{
    std::vector<sa::Ray> rays;
    for (int e = -6; e <= 6; ++e) {
        const double el = e * kPi / 18.0;
        for (int a = 0; a < 72; ++a) {
            const double az = a * 2.0 * kPi / 72.0;
            sa::Ray ray{};
            ray.direction = {std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el)};
            rays.push_back(ray);
        }
    }
    return rays;
}

// Both casters on the vehicle, the same rays: the same hit, geom, distance and normal.
// Returns the geom ids that were hit.
std::vector<int> expect_same_hits(const World& w, const double position[3], const double orientation[4],
                                  const std::vector<sa::Ray>& rays, double max_distance)
{
    ms::MujocoRayCaster reference;
    ms::MujocoBvhRayCaster bvh;
    std::string error;
    EXPECT_TRUE(reference.initialize(w.model, w.data, w.body("vehicle"), position, orientation, error)) << error;
    EXPECT_TRUE(bvh.initialize(w.model, w.data, w.body("vehicle"), position, orientation, error)) << error;
    std::vector<sa::RayHit> expected(rays.size()), actual(rays.size());
    EXPECT_TRUE(reference.cast(rays.data(), rays.size(), max_distance, expected.data(), error)) << error;
    EXPECT_TRUE(bvh.cast(rays.data(), rays.size(), max_distance, actual.data(), error)) << error;
    std::vector<int> geoms;
    for (std::size_t i = 0; i < rays.size(); ++i) {
        SCOPED_TRACE("ray " + std::to_string(i));
        EXPECT_EQ(actual[i].hit, expected[i].hit);
        if (!expected[i].hit || !actual[i].hit) continue;
        EXPECT_EQ(actual[i].object_id, expected[i].object_id);
        // The mj_ray caster restarts 1e-6 m past the vehicle's own geoms; the BVH caster
        // never meets them, so a ray that started inside the vehicle may differ by that much.
        EXPECT_NEAR(actual[i].distance, expected[i].distance, 1e-5);
        EXPECT_NEAR(actual[i].normal.x, expected[i].normal.x, 1e-9);
        EXPECT_NEAR(actual[i].normal.y, expected[i].normal.y, 1e-9);
        EXPECT_NEAR(actual[i].normal.z, expected[i].normal.z, 1e-9);
        geoms.push_back(static_cast<int>(expected[i].object_id));
    }
    return geoms;
}

bool contains(const std::vector<int>& ids, int id)
{
    for (const int v : ids)
        if (v == id) return true;
    return false;
}

}  // namespace

// [RIS-MJR-110] The BVH caster gives the hits of the mj_ray caster, for every geom kind
TEST(MujocoBvhRayCaster, T_MJR_B1_010_SameHitsAsMjRayOnEveryGeomKind)
{
    World w;
    ASSERT_NE(w.data, nullptr);
    const double position[3] = {0, 0, 0.6};
    const double orientation[4] = {1, 0, 0, 0};
    const auto hit = expect_same_hits(w, position, orientation, fan(), 20.0);
    // The fan sees the floor, the shapes, the mover and the wall; never the vehicle.
    for (const char* name : {"floor", "box", "sphere", "capsule", "cylinder", "mover", "wall"}) {
        EXPECT_TRUE(contains(hit, w.geom(name))) << name << " is hit";
    }
    EXPECT_FALSE(contains(hit, w.geom("chassis")));
    EXPECT_FALSE(contains(hit, w.geom("wheel")));
}

// [RIS-MJR-110] Transparent geoms and geoms with a transparent material are skipped, as by mj_ray
TEST(MujocoBvhRayCaster, T_MJR_B1_020_SkipsTransparentGeoms)
{
    World w;
    ASSERT_NE(w.data, nullptr);
    const double position[3] = {0, 0, 0.6};
    const double orientation[4] = {1, 0, 0, 0};
    std::vector<sa::Ray> rays(2);
    rays[0].direction = {-3.0, -1.5, 0.4};
    rays[1].direction = {-3.0, 1.5, 0.4};
    for (auto& r : rays) {
        const double n = std::sqrt(r.direction.x * r.direction.x + r.direction.y * r.direction.y
                                   + r.direction.z * r.direction.z);
        r.direction = {r.direction.x / n, r.direction.y / n, r.direction.z / n};
    }
    const auto hit = expect_same_hits(w, position, orientation, rays, 20.0);
    EXPECT_FALSE(contains(hit, w.geom("ghost")));
    EXPECT_FALSE(contains(hit, w.geom("glass")));
}

// [RIS-MJR-110] On equal distances the smaller geom id wins, as in mj_ray
TEST(MujocoBvhRayCaster, T_MJR_B1_030_EqualDistancesPickTheSmallerGeomId)
{
    World w;
    ASSERT_NE(w.data, nullptr);
    // Towards the two identical boxes tie_a and tie_b at x = 4.5, y = -3.
    const double position[3] = {0, 0, 0.5};
    const double orientation[4] = {1, 0, 0, 0};
    sa::Ray ray{};
    const double v[3] = {4.0, -3.0, 0.0};
    const double n = std::sqrt(v[0] * v[0] + v[1] * v[1]);
    ray.direction = {v[0] / n, v[1] / n, 0.0};
    const auto hit = expect_same_hits(w, position, orientation, {ray}, 20.0);
    ASSERT_EQ(hit.size(), 1u);
    EXPECT_EQ(hit[0], std::min(w.geom("tie_a"), w.geom("tie_b")));
}

// [RIS-MJR-110] Moving bodies are hit where the last mj_forward / mj_step put them
TEST(MujocoBvhRayCaster, T_MJR_B1_040_FollowsMovingBodies)
{
    World w;
    ASSERT_NE(w.data, nullptr);
    const double position[3] = {0, 0, 0.6};
    const double orientation[4] = {1, 0, 0, 0};
    // Move the mover in front of the sphere and turn the vehicle a little.
    const int mover_q = w.model->jnt_qposadr[w.model->body_jntadr[w.body("mover")]];
    w.data->qpos[mover_q] = 0.0;
    w.data->qpos[mover_q + 1] = 3.0;
    const int vehicle_q = w.model->jnt_qposadr[w.model->body_jntadr[w.body("vehicle")]];
    w.data->qpos[vehicle_q + 3] = std::cos(0.2);
    w.data->qpos[vehicle_q + 6] = std::sin(0.2);
    mj_forward(w.model, w.data);
    const auto hit = expect_same_hits(w, position, orientation, fan(), 20.0);
    EXPECT_TRUE(contains(hit, w.geom("mover")));
}

// [RIS-MJR-040] Hits beyond the cast distance are no hit, as for the mj_ray caster
TEST(MujocoBvhRayCaster, T_MJR_B1_050_EnforcesMaximumDistance)
{
    World w;
    ASSERT_NE(w.data, nullptr);
    const double position[3] = {0, 0, 0.6};
    const double orientation[4] = {1, 0, 0, 0};
    for (const double max_distance : {0.5, 3.0, 5.5, 7.0}) {
        SCOPED_TRACE("max " + std::to_string(max_distance));
        expect_same_hits(w, position, orientation, fan(), max_distance);
    }
}

// [RIS-MJR-060] The caster reads the model and data and never changes them
TEST(MujocoBvhRayCaster, T_MJR_B1_060_DoesNotModifyModelOrData)
{
    World w;
    ASSERT_NE(w.data, nullptr);
    const std::vector<mjtNum> xpos(w.data->xpos, w.data->xpos + 3 * w.model->nbody);
    const std::vector<mjtNum> geom_xpos(w.data->geom_xpos, w.data->geom_xpos + 3 * w.model->ngeom);
    const auto pstack = w.data->pstack;
    ms::MujocoBvhRayCaster bvh;
    std::string error;
    const double position[3] = {0, 0, 0.6};
    const double orientation[4] = {1, 0, 0, 0};
    ASSERT_TRUE(bvh.initialize(w.model, w.data, w.body("vehicle"), position, orientation, error)) << error;
    auto rays = fan();
    std::vector<sa::RayHit> hits(rays.size());
    ASSERT_TRUE(bvh.cast(rays.data(), rays.size(), 20.0, hits.data(), error)) << error;
    EXPECT_EQ(std::memcmp(xpos.data(), w.data->xpos, xpos.size() * sizeof(mjtNum)), 0);
    EXPECT_EQ(std::memcmp(geom_xpos.data(), w.data->geom_xpos, geom_xpos.size() * sizeof(mjtNum)), 0);
    EXPECT_EQ(w.data->pstack, pstack);
}

// [RIS-MJR-050] An unknown body, or a model with an SDF geom or a flex, is an initialization error
TEST(MujocoBvhRayCaster, T_MJR_B1_070_RejectsInvalidInitializationAndUse)
{
    World w;
    ASSERT_NE(w.data, nullptr);
    ms::MujocoBvhRayCaster bvh;
    std::string error;
    const double position[3] = {0, 0, 0};
    const double orientation[4] = {1, 0, 0, 0};
    sa::Ray ray{};
    sa::RayHit hit{};
    EXPECT_FALSE(bvh.cast(&ray, 1, 1.0, &hit, error));  // not initialized
    EXPECT_FALSE(bvh.initialize(w.model, w.data, 0, position, orientation, error));
    EXPECT_FALSE(bvh.initialize(w.model, w.data, w.model->nbody, position, orientation, error));
    EXPECT_FALSE(bvh.initialize(nullptr, w.data, w.body("vehicle"), position, orientation, error));
    EXPECT_TRUE(bvh.initialize(w.model, w.data, w.body("vehicle"), position, orientation, error)) << error;
    EXPECT_FALSE(bvh.cast(nullptr, 1, 1.0, &hit, error));
}

// ---- Through the provider entry point (hakoniwa-sensor-adapter ray_caster_provider.hpp) ----

#include "hakoniwa/sensor_adapter/ray_caster_provider.hpp"

HAKO_RAY_CASTER_PROVIDER_DECLARE(hakoniwa);

namespace {

std::unique_ptr<sa::IRayCastWorld> provider_world(const World& w, std::string& error)
{
    const auto* provider = HAKO_RAY_CASTER_PROVIDER_ENTRY(hakoniwa)();
    if (provider == nullptr || provider->version != sa::kRayCasterProviderVersion) return nullptr;
    sa::RayCastWorldSetup setup;
    setup.physics_version = mjVERSION_HEADER;
    setup.model = w.model;
    setup.data = w.data;
    return provider->create_world(setup, error);
}

}  // namespace

// [RCP-001][RCP-100..150] The provider's casters give the hits of the mj_ray caster
TEST(MujocoRayCasterProvider, T_MJR_P1_010_SameHitsAsMjRay)
{
    World w;
    ASSERT_NE(w.data, nullptr);
    const auto* provider = HAKO_RAY_CASTER_PROVIDER_ENTRY(hakoniwa)();
    ASSERT_NE(provider, nullptr);
    EXPECT_STREQ(provider->name, "hakoniwa");
    std::string error;
    auto world = provider_world(w, error);
    ASSERT_NE(world, nullptr) << error;
    ASSERT_TRUE(world->begin_step(error)) << error;
    sa::RayCasterMount mount;
    mount.body = "vehicle";
    mount.position_m = {0.0, 0.0, 0.6};
    auto caster = world->create_caster(mount, error);
    ASSERT_NE(caster, nullptr) << error;

    ms::MujocoRayCaster reference;
    const double position[3] = {0, 0, 0.6};
    const double orientation[4] = {1, 0, 0, 0};
    ASSERT_TRUE(reference.initialize(w.model, w.data, w.body("vehicle"), position, orientation, error)) << error;
    const auto rays = fan();
    std::vector<sa::RayHit> expected(rays.size()), actual(rays.size());
    ASSERT_TRUE(reference.cast(rays.data(), rays.size(), 20.0, expected.data(), error)) << error;
    ASSERT_TRUE(caster->cast(rays.data(), rays.size(), 20.0, actual.data(), error)) << error;
    for (std::size_t i = 0; i < rays.size(); ++i) {
        SCOPED_TRACE("ray " + std::to_string(i));
        ASSERT_EQ(actual[i].hit, expected[i].hit);
        if (!expected[i].hit) continue;
        EXPECT_EQ(actual[i].object_id, expected[i].object_id);
        EXPECT_NEAR(actual[i].distance, expected[i].distance, 1e-5);
    }
}

// [RCP-030][RCP-130] The mount body's subtree is never hit; exclude_root_body adds another subtree
TEST(MujocoRayCasterProvider, T_MJR_P1_020_ExcludesMountAndRootSubtrees)
{
    World w;
    ASSERT_NE(w.data, nullptr);
    std::string error;
    auto world = provider_world(w, error);
    ASSERT_NE(world, nullptr) << error;
    // Mounted on the wheel, looking at the chassis: the chassis is hit unless it is excluded.
    sa::RayCasterMount mount;
    mount.body = "wheel";
    // From beside the chassis (wheel frame (-0.8, 0, 0.2) = vehicle frame (0, 0.6, 0)) towards -y:
    // the ray meets the chassis' side face at y = 0.5.
    sa::Ray ray{};
    ray.direction = {0.0, -1.0, 0.0};
    ray.origin = {-0.8, 0.0, 0.2};
    sa::RayHit hit{};
    auto own = world->create_caster(mount, error);
    ASSERT_NE(own, nullptr) << error;
    ASSERT_TRUE(own->cast(&ray, 1, 5.0, &hit, error)) << error;
    ASSERT_TRUE(hit.hit);
    EXPECT_EQ(hit.object_id, w.geom("chassis"));

    mount.exclude_root_body = "vehicle";
    auto excluded = world->create_caster(mount, error);
    ASSERT_NE(excluded, nullptr) << error;
    ASSERT_TRUE(excluded->cast(&ray, 1, 5.0, &hit, error)) << error;
    EXPECT_TRUE(!hit.hit || (hit.object_id != w.geom("chassis") && hit.object_id != w.geom("wheel")));

    mount.exclude_root_body = "no_such_body";
    EXPECT_EQ(world->create_caster(mount, error), nullptr);
    mount.exclude_root_body.clear();
    mount.body = "world";
    EXPECT_EQ(world->create_caster(mount, error), nullptr);
}

// [RCP-070] Another MuJoCo version, or no model, is refused with an error
TEST(MujocoRayCasterProvider, T_MJR_P1_030_RefusesAnotherMujocoVersion)
{
    World w;
    ASSERT_NE(w.data, nullptr);
    const auto* provider = HAKO_RAY_CASTER_PROVIDER_ENTRY(hakoniwa)();
    sa::RayCastWorldSetup setup;
    setup.physics_version = mjVERSION_HEADER + 1;
    setup.model = w.model;
    setup.data = w.data;
    std::string error;
    EXPECT_EQ(provider->create_world(setup, error), nullptr);
    EXPECT_NE(error.find("built for MuJoCo"), std::string::npos) << error;
    setup.physics_version = mjVERSION_HEADER;
    setup.model = nullptr;
    error.clear();
    EXPECT_EQ(provider->create_world(setup, error), nullptr);
    EXPECT_FALSE(error.empty());
}

// ---- Threads ----

#include <atomic>
#include <thread>

#include "hakoniwa/mujoco_sensors/ray_cast_thread_pool.hpp"

// [RCP-160] The pool hands out every index of a batch exactly once, run after run
TEST(RayCastThreadPool, T_MJR_T1_010_CoversEveryIndexOnce)
{
    ms::RayCastThreadPool pool(5);
    EXPECT_EQ(pool.concurrency(), 6u);
    for (const std::size_t count : {std::size_t{0}, std::size_t{1}, std::size_t{511}, std::size_t{512},
                                    std::size_t{513}, std::size_t{100000}}) {
        for (int repeat = 0; repeat < 20; ++repeat) {
            std::vector<std::atomic<int>> seen(count);
            pool.run(count, 512, [&](std::size_t begin, std::size_t end) {
                ASSERT_LT(begin, end);
                ASSERT_LE(end, count);
                for (std::size_t i = begin; i < end; ++i) seen[i].fetch_add(1);
            });
            for (std::size_t i = 0; i < count; ++i) ASSERT_EQ(seen[i].load(), 1) << "count " << count << " index " << i;
        }
    }
}

// [RCP-160] run() from several threads at once: each batch is still covered exactly once
TEST(RayCastThreadPool, T_MJR_T1_020_ServesConcurrentCallers)
{
    ms::RayCastThreadPool pool(3);
    constexpr std::size_t kCount = 20000;
    std::vector<std::vector<int>> seen(4, std::vector<int>(kCount, 0));
    std::vector<std::thread> callers;
    for (int c = 0; c < 4; ++c) {
        callers.emplace_back([&, c] {
            for (int repeat = 0; repeat < 10; ++repeat) {
                pool.run(kCount, 256, [&](std::size_t begin, std::size_t end) {
                    for (std::size_t i = begin; i < end; ++i) ++seen[c][i];
                });
            }
        });
    }
    for (auto& t : callers) t.join();
    for (int c = 0; c < 4; ++c)
        for (std::size_t i = 0; i < kCount; ++i) ASSERT_EQ(seen[c][i], 10) << "caller " << c << " index " << i;
}

// [RCP-080] The pool size: the host's thread count, 0 = hardware concurrency, the
// HAKO_RAY_CAST_THREADS environment variable overriding both
TEST(RayCastThreadPool, T_MJR_T1_030_ThreadCountFromHostOrEnvironment)
{
    std::optional<std::string> previous;
    if (const char* value = std::getenv("HAKO_RAY_CAST_THREADS")) previous = value;
    const auto set_env = [](const char* value) {
#ifdef _WIN32
        _putenv_s("HAKO_RAY_CAST_THREADS", value ? value : "");
#else
        if (value) setenv("HAKO_RAY_CAST_THREADS", value, 1);
        else unsetenv("HAKO_RAY_CAST_THREADS");
#endif
    };
    set_env(nullptr);
    EXPECT_EQ(ms::RayCastThreadPool::workers_for(1), 0u);
    EXPECT_EQ(ms::RayCastThreadPool::workers_for(4), 3u);
    EXPECT_EQ(ms::RayCastThreadPool::workers_for(1000), 255u);
    const unsigned hardware = std::thread::hardware_concurrency();
    EXPECT_EQ(ms::RayCastThreadPool::workers_for(0), hardware > 1 ? hardware - 1 : 0u);
    set_env("2");
    EXPECT_EQ(ms::RayCastThreadPool::workers_for(4), 1u);
    EXPECT_EQ(ms::RayCastThreadPool::workers_for(0), 1u);
    set_env(previous ? previous->c_str() : nullptr);
}

// [RCP-150][RCP-160] With a pool the hits are those without one, ray by ray, and those of mj_ray
TEST(MujocoBvhRayCaster, T_MJR_B1_080_ThreadsGiveTheSameHits)
{
    World w;
    ASSERT_NE(w.data, nullptr);
    const double position[3] = {0, 0, 0.6};
    const double orientation[4] = {1, 0, 0, 0};
    std::string error;
    ms::MujocoBvhRayCaster single;
    ms::MujocoBvhRayCaster threaded;
    ASSERT_TRUE(single.initialize(w.model, w.data, w.body("vehicle"), position, orientation, error)) << error;
    ASSERT_TRUE(threaded.initialize(w.model, w.data, w.body("vehicle"), position, orientation, error)) << error;
    ms::RayCastThreadPool pool(7);
    threaded.set_thread_pool(&pool);
    // A dense fan: 120 elevations x 360 azimuths, many chunks.
    std::vector<sa::Ray> rays;
    for (int e = 0; e < 120; ++e) {
        const double el = -1.2 + e * 0.02;
        for (int a = 0; a < 360; ++a) {
            const double az = a * kPi / 180.0;
            sa::Ray r{};
            r.direction = {std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el)};
            rays.push_back(r);
        }
    }
    std::vector<sa::RayHit> a(rays.size()), b(rays.size());
    ASSERT_TRUE(single.cast(rays.data(), rays.size(), 20.0, a.data(), error)) << error;
    for (int repeat = 0; repeat < 5; ++repeat) {
        ASSERT_TRUE(threaded.cast(rays.data(), rays.size(), 20.0, b.data(), error)) << error;
        for (std::size_t i = 0; i < rays.size(); ++i) {
            ASSERT_EQ(b[i].hit, a[i].hit) << "ray " << i;
            ASSERT_EQ(b[i].object_id, a[i].object_id) << "ray " << i;
            ASSERT_EQ(b[i].distance, a[i].distance) << "ray " << i;  // bit for bit
            ASSERT_EQ(b[i].normal.x, a[i].normal.x) << "ray " << i;
            ASSERT_EQ(b[i].normal.y, a[i].normal.y) << "ray " << i;
            ASSERT_EQ(b[i].normal.z, a[i].normal.z) << "ray " << i;
        }
    }
    // And the mj_ray caster on the same rays.
    ms::MujocoRayCaster reference;
    ASSERT_TRUE(reference.initialize(w.model, w.data, w.body("vehicle"), position, orientation, error)) << error;
    std::vector<sa::RayHit> c(rays.size());
    ASSERT_TRUE(reference.cast(rays.data(), rays.size(), 20.0, c.data(), error)) << error;
    for (std::size_t i = 0; i < rays.size(); ++i) {
        ASSERT_EQ(b[i].hit, c[i].hit) << "ray " << i;
        if (c[i].hit) ASSERT_EQ(b[i].object_id, c[i].object_id) << "ray " << i;
    }
}

// [RCP-150] A world geom that collides with nothing is not in MuJoCo's world BVH, yet mj_ray
// sees it: the caster hits it too
TEST(MujocoBvhRayCaster, T_MJR_B1_090_HitsWorldGeomsThatCollideWithNothing)
{
    World w;
    ASSERT_NE(w.data, nullptr);
    const int rail = w.geom("rail");
    const int a = w.model->body_bvhadr[0];
    bool in_bvh = false;
    for (int n = 0; n < w.model->body_bvhnum[0]; ++n) in_bvh = in_bvh || w.model->bvh_nodeid[a + n] == rail;
    ASSERT_FALSE(in_bvh) << "the test needs a geom outside the world BVH";
    const double position[3] = {0, 0, 0.6};
    const double orientation[4] = {1, 0, 0, 0};
    std::string error;
    ms::MujocoBvhRayCaster bvh;
    ms::MujocoRayCaster reference;
    ASSERT_TRUE(bvh.initialize(w.model, w.data, w.body("vehicle"), position, orientation, error)) << error;
    ASSERT_TRUE(reference.initialize(w.model, w.data, w.body("vehicle"), position, orientation, error)) << error;
    // Toward a point inside the tetrahedron at (2,-4,3) + (0.2,0.2,0.2), from the mount at z 1.1.
    sa::Ray ray{};
    const double t[3] = {2.2, -3.8, 3.2 - 1.1};
    const double n = std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
    ray.direction = {t[0] / n, t[1] / n, t[2] / n};
    sa::RayHit a_hit{}, b_hit{};
    ASSERT_TRUE(reference.cast(&ray, 1, 20.0, &a_hit, error)) << error;
    ASSERT_TRUE(bvh.cast(&ray, 1, 20.0, &b_hit, error)) << error;
    ASSERT_TRUE(a_hit.hit);
    EXPECT_EQ(a_hit.object_id, rail);
    EXPECT_TRUE(b_hit.hit);
    EXPECT_EQ(b_hit.object_id, rail);
    EXPECT_EQ(b_hit.distance, a_hit.distance);
}

TEST(MujocoBvhRayCaster, T_MJR_B1_100_LeafBoundsContainEachGeom)
{
    World w;
    ASSERT_NE(w.data, nullptr);
    const double position[3] = {0, 0, 0};
    const double orientation[4] = {1, 0, 0, 0};
    std::string error;
    ms::MujocoBvhRayCaster bvh;
    ASSERT_TRUE(bvh.initialize(w.model, w.data, w.body("vehicle"), position, orientation, error)) << error;

    const auto& nodes = ms::MujocoBvhRayCasterTestAccess::nodes(bvh);
    const auto& geoms = ms::MujocoBvhRayCasterTestAccess::geoms(bvh);
    std::vector<int> seen(w.model->ngeom, 0);
    for (const auto& node : nodes) {
        ASSERT_GE(node.count, 0);
        ASSERT_LE(node.count, 4);
        if (node.count == 0) continue;
        for (int i = node.first; i < node.first + node.count; ++i) {
            const int g = geoms.at(i);
            SCOPED_TRACE("geom " + std::to_string(g));
            ++seen.at(g);
            const mjtNum* pos = w.data->geom_xpos + 3 * g;
            const mjtNum* mat = w.data->geom_xmat + 9 * g;
            const auto expect_world_inside = [&](const mjtNum p[3]) {
                for (int k = 0; k < 3; ++k) {
                    EXPECT_LE(node.bounds[k], p[k]);
                    EXPECT_GE(node.bounds[k + 3], p[k]);
                }
            };
            const auto expect_inside = [&](const mjtNum local[3]) {
                mjtNum world[3];
                mju_mulMatVec3(world, mat, local);
                mju_addTo3(world, pos);
                expect_world_inside(world);
            };
            if (w.model->geom_type[g] == mjGEOM_MESH) {
                const int mesh = w.model->geom_dataid[g];
                const int first = w.model->mesh_vertadr[mesh];
                const int count = w.model->mesh_vertnum[mesh];
                mjtNum center[3] = {0, 0, 0};
                for (int v = first; v < first + count; ++v) {
                    const float* vert = w.model->mesh_vert + 3 * v;
                    const mjtNum local[3] = {vert[0], vert[1], vert[2]};
                    expect_inside(local);
                    mju_addToScl3(center, local, 1.0 / count);
                }
                mjtNum world_center[3];
                mju_mulMatVec3(world_center, mat, center);
                mju_addTo3(world_center, pos);
                for (int k = 0; k < 3; ++k) {
                    mjtNum start[3], dir[3] = {0, 0, 0};
                    mju_copy3(start, world_center);
                    start[k] += 2;
                    dir[k] = -1;
                    const mjtNum distance = mj_rayMesh(w.model, w.data, g, start, dir, nullptr);
                    ASSERT_GE(distance, 0);
                    mju_addToScl3(start, dir, distance);
                    expect_world_inside(start);
                }
            } else {
                const mjtNum* box = w.model->geom_aabb + 6 * g;
                for (int corner = 0; corner < 8; ++corner) {
                    mjtNum local[3];
                    for (int k = 0; k < 3; ++k) {
                        local[k] = box[k] + ((corner & (1 << k)) ? box[k + 3] : -box[k + 3]);
                    }
                    expect_inside(local);
                }
            }
        }
    }
    for (const char* name : {"box", "sphere", "capsule", "cylinder", "ellipsoid", "mesh",
                             "tie_a", "tie_b", "wall", "rail"}) {
        EXPECT_EQ(seen.at(w.geom(name)), 1) << name;
    }
    EXPECT_EQ(geoms.size(), 10u);
    EXPECT_EQ(seen.at(w.geom("field")), 0);
    const auto& fields = ms::MujocoBvhRayCasterTestAccess::height_field_geoms(bvh);
    ASSERT_EQ(fields.size(), 1u);
    EXPECT_EQ(fields.front().id, w.geom("field"));
}

TEST(MujocoBvhRayCaster, T_MJR_B1_110_MatchesMjRayWithOverlappingGeoms)
{
    std::string xml = R"(<mujoco><worldbody><body name="vehicle"/>)";
    for (int i = 0; i < 48; ++i) {
        xml += R"(<geom type="box" pos="5 0 0" size="1 1 1" contype="0" conaffinity="0"/>)";
    }
    for (int y = -12; y <= 12; ++y) {
        for (int z = -4; z <= 4; ++z) {
            xml += "<geom type=\"box\" size=\"1.1 0.7 0.4\" euler=\"20 0 25\" pos=\"";
            xml += std::to_string(8 + 0.15 * y) + " " + std::to_string(0.4 * y) + " " + std::to_string(0.35 * z);
            xml += "\"/>";
        }
    }
    xml += "</worldbody></mujoco>";
    World w(xml.c_str());
    ASSERT_NE(w.data, nullptr);
    const double position[3] = {0, 0, 0};
    const double orientation[4] = {1, 0, 0, 0};
    std::string error;
    ms::MujocoBvhRayCaster bvh;
    const int mount = w.body("vehicle");
    ASSERT_TRUE(bvh.initialize(w.model, w.data, mount, position, orientation, error)) << error;

    auto rays = fan();
    const std::size_t axis_index = rays.size();
    sa::Ray axis{};
    axis.direction = {1, 0, 0};
    rays.push_back(axis);
    for (int i = -10; i <= 10; ++i) {
        axis.origin = {5, 0.2 * i, 0};
        rays.push_back(axis);
    }
    for (const double limit : {4.0, 12.0}) {
        std::vector<sa::RayHit> hits(rays.size());
        ASSERT_TRUE(bvh.cast(rays.data(), rays.size(), limit, hits.data(), error)) << error;
        EXPECT_TRUE(hits[axis_index].hit);
        EXPECT_EQ(hits[axis_index].object_id, 0);
        EXPECT_EQ(hits[axis_index].distance, 4.0);
        for (std::size_t i = 0; i < rays.size(); ++i) {
            SCOPED_TRACE("ray " + std::to_string(i));
            const auto& o = rays[i].origin;
            const auto& d = rays[i].direction;
            const mjtNum start[3] = {o.x, o.y, o.z};
            const mjtNum direction[3] = {d.x, d.y, d.z};
            int geom = -1;
            mjtNum normal[3];
            const mjtNum distance = mj_ray(w.model, w.data, start, direction, nullptr, 1, mount, &geom, normal);
            ASSERT_EQ(hits[i].hit, distance >= 0 && distance <= limit);
            if (!hits[i].hit) continue;
            EXPECT_EQ(hits[i].object_id, geom);
            EXPECT_NEAR(hits[i].distance, distance, 1e-12);
        }
    }
}

TEST(MujocoBvhRayCaster, T_MJR_B1_120_PacketsMatchSingleRayBits)
{
    World w(R"(
<mujoco>
<asset><mesh name="tetra" vertex="0 0 0  1 0 0  0 1 0  0 0 1"/></asset>
<worldbody>
    <body name="vehicle"/>
    <geom name="near" type="box" pos="3 -1.25 0" size="1 0.75 1"/>
    <geom type="box" pos="3 -1.25 0" size="1 0.75 1"/>
    <geom name="far" type="box" pos="6 0.5 0" size="1 2 1"/>
    <geom type="box" pos="6 0.5 0" size="1 2 1"/>
    <geom type="box" pos="7 1 0" size="2 0.75 1"/>
    <geom name="back" type="box" pos="-4 0 0" size="1 1 1"/>
    <geom name="mesh" type="mesh" mesh="tetra" pos="-0.1 3.5 -0.1"/>
</worldbody></mujoco>
)");
    ASSERT_NE(w.data, nullptr);
    const double position[3] = {0, 0, 0};
    const double orientation[4] = {1, 0, 0, 0};
    ms::RayCastThreadPool pool(3);
    ms::MujocoBvhRayCaster bvh;
    std::string error;
    ASSERT_TRUE(bvh.initialize(w.model, w.data, w.body("vehicle"), position, orientation, error)) << error;
    bvh.set_thread_pool(&pool);

    // Near hit, farther hit, and miss occur within the same packet.
    const std::array<sa::Vector3, 8> directions{{
        {0.8, -0.6, 0}, {1, 0, 0}, {0, 0, 1}, {-1, 0, 0},
        {0.8, 0.6, 0}, {1, 0, -0.0}, {0, 1, 0}, {1, 0, 0},
    }};
    std::vector<sa::Ray> rays;
    for (std::size_t i = 0; i < 269; ++i) rays.push_back({{}, directions[i % directions.size()]});
    // Alternate origins partway through a packet, including an origin inside a box.
    for (std::size_t i = 51; i < 67; ++i) rays[i].origin = {5.5, static_cast<double>(i % 2), 0};
    for (std::size_t i = 192; i < 216; ++i) rays[i].direction = {1, 0, 0};

    const auto same_bits = [](double a, double b) { return std::memcmp(&a, &b, sizeof(a)) == 0; };
    for (const double limit : {4.0, 5.0, 20.0}) {
        std::vector<sa::RayHit> single(rays.size()), batch(rays.size());
        for (std::size_t i = 0; i < rays.size(); ++i) {
            ASSERT_TRUE(bvh.cast(&rays[i], 1, limit, &single[i], error)) << error;
        }
        ASSERT_TRUE(single[0].hit);
        EXPECT_EQ(single[0].object_id, w.geom("near"));
        EXPECT_EQ(single[0].distance, 2.5);
        EXPECT_EQ(single[1].hit, limit >= 5.0);
        if (single[1].hit) EXPECT_EQ(single[1].object_id, w.geom("far"));
        EXPECT_FALSE(single[2].hit);
        ASSERT_TRUE(single[3].hit);
        EXPECT_EQ(single[3].distance, 3.0);
        EXPECT_TRUE(single[6].hit);
        EXPECT_EQ(single[6].object_id, w.geom("mesh"));

        for (const std::size_t count : {3u, 7u, 9u, 17u, 267u, 269u}) {
            ASSERT_TRUE(bvh.cast(rays.data(), count, limit, batch.data(), error)) << error;
            for (std::size_t i = 0; i < count; ++i) {
                SCOPED_TRACE("limit " + std::to_string(limit) + " count " + std::to_string(count) +
                             " ray " + std::to_string(i));
                EXPECT_EQ(batch[i].hit, single[i].hit);
                EXPECT_EQ(batch[i].object_id, single[i].object_id);
                EXPECT_TRUE(same_bits(batch[i].distance, single[i].distance));
                EXPECT_TRUE(same_bits(batch[i].normal.x, single[i].normal.x));
                EXPECT_TRUE(same_bits(batch[i].normal.y, single[i].normal.y));
                EXPECT_TRUE(same_bits(batch[i].normal.z, single[i].normal.z));
            }
        }
    }
}

namespace {

const char* kMeshWorld = R"(
<mujoco>
  <asset>
    <mesh name="tetra" vertex="0 0 0  1 0 0  0 1 0  0 0 1" face="0 2 1  0 1 3  0 3 2  1 2 3"/>
    <mesh name="second" vertex="0 0 0  1 0 0  0 1 0  0 0 1" face="0 2 1  0 1 3  0 3 2  1 2 3"/>
  </asset>
  <worldbody>
    <body name="vehicle"/>
    <geom name="first" type="mesh" mesh="tetra" pos="5 0 0"/>
    <geom name="overlap" type="mesh" mesh="second" pos="5 0 0"/>
    <body name="mover" pos="10 10 0">
      <freejoint/>
      <geom name="moving" type="mesh" mesh="tetra" euler="30 0 90" contype="0" conaffinity="0"/>
      <geom name="hidden" type="box" size="0.5 0.5 0.5" pos="-2 0 0" rgba="1 1 1 0"/>
    </body>
  </worldbody>
</mujoco>
)";

constexpr double kMountOrigin[3] = {};
constexpr double kMountRotation[4] = {1, 0, 0, 0};
using BvhAccess = ms::MujocoBvhRayCasterTestAccess;

// The builds whose mesh and height-field walks are checked against MuJoCo bit by bit
// (mujoco_ray_arithmetic.hpp). The others use MuJoCo's own ray tests.
bool fast_walks_expected()
{
#if defined(mjUSESINGLE)
    return false;
#elif defined(__APPLE__) && defined(__aarch64__)
    return mj_version() == 3016000 || mj_version() == 4002000;
#elif defined(__APPLE__) && defined(__x86_64__)
    return mj_version() == 4002000;
#elif defined(__x86_64__) || defined(_M_X64)
    return mj_version() == 3016000 || mj_version() == 4002000;
#else
    return false;
#endif
}

bool same_bits(mjtNum a, mjtNum b)
{
    return std::memcmp(&a, &b, sizeof(a)) == 0;
}

mjtNum expect_mesh_bits(const World& w, const ms::MujocoBvhRayCaster& caster, int geom,
                       const mjtNum start[3], const mjtNum dir[3])
{
    mjtNum expected_normal[3]{}, normal[3]{};
    const mjtNum expected = mj_rayMesh(w.model, w.data, geom, start, dir, expected_normal);
    const mjtNum distance = BvhAccess::ray_mesh(caster, geom, start, dir, 100, normal);
    EXPECT_TRUE(same_bits(distance, expected)) << std::hexfloat << distance << " vs " << expected;
    if (distance >= 0 && expected >= 0) {
        EXPECT_EQ(std::memcmp(normal, expected_normal, sizeof(normal)), 0);
        const auto at_limit = BvhAccess::ray_mesh(caster, geom, start, dir, expected, normal);
        EXPECT_TRUE(same_bits(at_limit, expected)) << std::hexfloat << at_limit << " vs " << expected;
        const mjtNum below = std::nextafter(expected, -1.0);
        const auto clipped = BvhAccess::ray_mesh(caster, geom, start, dir, below, normal);
        EXPECT_TRUE(clipped < 0 || clipped > below);
    }
    return expected;
}

}  // namespace

TEST(MujocoBvhRayCaster, T_MJR_B1_130_MeshEdgesAndVerticesMatchMjRayMeshBits)
{
    World w(kMeshWorld);
    ASSERT_NE(w.data, nullptr);
    ms::MujocoBvhRayCaster caster;
    std::string error;
    ASSERT_TRUE(caster.initialize(w.model, w.data, w.body("vehicle"), kMountOrigin, kMountRotation, error)) << error;
    const int geom = w.geom("first");
    const int mesh = w.model->geom_dataid[geom];
    if (fast_walks_expected()) ASSERT_GE(BvhAccess::mesh_roots(caster)[mesh], 0);
    const int vert = w.model->mesh_vertadr[mesh];
    mjtNum* mat = w.data->geom_xmat + 9 * geom;
    mju_zero(mat, 9);
    mat[0] = mat[4] = mat[8] = 1;
    mju_zero3(w.data->geom_xpos + 3 * geom);
    int hits = 0;
    int diagonal_hits = 0;
    int along_edges = 0;
    for (int i = 0; i < 4; ++i) {
        const float* a = w.model->mesh_vert + 3 * (vert + i);
        for (int j = i; j < 4; ++j) {
            const float* b = w.model->mesh_vert + 3 * (vert + j);
            for (int axis = 0; axis < 3; ++axis) {
                for (const mjtNum side : {-1, 1}) {
                    mjtNum start[3], dir[3]{};
                    for (int k = 0; k < 3; ++k) start[k] = (mjtNum(a[k]) + b[k]) * 0.5;
                    start[axis] += side * 2;
                    dir[axis] = -side;
                    hits += expect_mesh_bits(w, caster, geom, start, dir) >= 0;
                }
            }
            for (const mjtNum sx : {-1, 1}) {
                for (const mjtNum sy : {-1, 1}) {
                    const mjtNum dir[3] = {sx, sy, 1};
                    mjtNum start[3];
                    for (int k = 0; k < 3; ++k) start[k] = (mjtNum(a[k]) + b[k]) * 0.5 - 2 * dir[k];
                    diagonal_hits += expect_mesh_bits(w, caster, geom, start, dir) >= 0;
                }
            }
            if (i == j) continue;
            mjtNum start[3], dir[3];
            for (int k = 0; k < 3; ++k) {
                dir[k] = mjtNum(b[k]) - a[k];
                start[k] = mjtNum(a[k]) - dir[k];
            }
            along_edges += expect_mesh_bits(w, caster, geom, start, dir) >= 0;
        }
    }
    EXPECT_GT(hits, 0);
    EXPECT_GT(diagonal_hits, 0);
    EXPECT_GT(along_edges, 0);
}

TEST(MujocoBvhRayCaster, T_MJR_B1_140_OverlappingMeshHitsKeepLowerGeomId)
{
    World w(kMeshWorld);
    ASSERT_NE(w.data, nullptr);
    ms::MujocoBvhRayCaster caster;
    std::string error;
    ASSERT_TRUE(caster.initialize(w.model, w.data, w.body("vehicle"), kMountOrigin, kMountRotation, error)) << error;
    std::vector<sa::Ray> rays(9, {{0, 0.2, 0.2}, {1, 0, 0}});
    std::vector<sa::RayHit> hits(rays.size());
    const mjtNum start[3] = {0, 0.2, 0.2}, dir[3] = {1, 0, 0};
    const int first = w.geom("first"), overlap = w.geom("overlap");
    ASSERT_NE(w.model->geom_dataid[first], w.model->geom_dataid[overlap]);
    mjtNum normal[3];
    const mjtNum distance = mj_rayMesh(w.model, w.data, first, start, dir, normal);
    ASSERT_GE(distance, 0);
    EXPECT_TRUE(same_bits(distance, mj_rayMesh(w.model, w.data, overlap, start, dir, nullptr)));
    ASSERT_TRUE(caster.cast(rays.data(), rays.size(), distance, hits.data(), error)) << error;
    for (const auto& hit : hits) {
        ASSERT_TRUE(hit.hit);
        EXPECT_EQ(hit.object_id, first);
        EXPECT_TRUE(same_bits(hit.distance, distance));
        EXPECT_EQ(hit.normal.x, normal[0]);
        EXPECT_EQ(hit.normal.y, normal[1]);
        EXPECT_EQ(hit.normal.z, normal[2]);
    }
}

TEST(MujocoBvhRayCaster, T_MJR_B1_150_SharedMeshUsesCurrentMovingBodyPose)
{
    World w(kMeshWorld);
    ASSERT_NE(w.data, nullptr);
    ms::MujocoBvhRayCaster caster;
    std::string error;
    ASSERT_TRUE(caster.initialize(w.model, w.data, w.body("vehicle"), kMountOrigin, kMountRotation, error)) << error;
    const int geom = w.geom("moving");
    EXPECT_EQ(w.model->geom_dataid[geom], w.model->geom_dataid[w.geom("first")]);
    const int adr = w.model->jnt_qposadr[w.model->body_jntadr[w.body("mover")]];
    const sa::Ray ray{{0, -0.35, 0.3}, {1, 0, 0}};
    const mjtNum start[3] = {0, -0.35, 0.3}, dir[3] = {1, 0, 0};
    for (const auto y : {20.0, -0.6, 20.0}) {
        w.data->qpos[adr + 1] = y;
        mj_forward(w.model, w.data);
        const mjtNum distance = expect_mesh_bits(w, caster, geom, start, dir);
        const bool near = y < 0;
        ASSERT_EQ(distance >= 0, near);
        sa::RayHit hit;
        ASSERT_TRUE(caster.cast(&ray, 1, 100, &hit, error)) << error;
        ASSERT_EQ(hit.hit, near);
        if (!near) continue;
        EXPECT_EQ(hit.object_id, geom);
        EXPECT_TRUE(same_bits(hit.distance, distance));
    }
}

namespace {

constexpr char kHeightFieldWorld[] = R"(
<mujoco>
  <asset>
    <hfield name="surface" nrow="3" ncol="3" size="2 2 1 0.5" elevation="1 0 0.75 0.5 0.25 1 1 0.5 0"/>
  </asset>
  <worldbody>
    <geom name="field" type="hfield" hfield="surface"/>
    <geom name="rotated" type="hfield" hfield="surface" pos="8 -4 3" euler="23 -31 17"/>
    <geom name="cover" type="box" pos="0 0 2" size="0.5 0.5 0.2"/>
    <geom name="base_tie" type="box" pos="-1 0 -0.375" size="0.2 0.2 0.125"/>
    <body name="vehicle"/>
  </worldbody>
</mujoco>
)";

mjtNum expect_hfield_bits(const World& w, const ms::MujocoBvhRayCaster& caster, int geom,
                         const mjtNum start[3], const mjtNum dir[3])
{
    mjtNum want[3], actual[3];
    const mjtNum expected = mj_rayHfield(w.model, w.data, geom, start, dir, want);
    const mjtNum distance = BvhAccess::ray_hfield(caster, geom, start, dir, std::max(mjtNum(100), expected), actual);
    EXPECT_TRUE(same_bits(distance, expected)) << std::hexfloat << distance << " vs " << expected;
    EXPECT_EQ(std::memcmp(actual, want, sizeof(actual)), 0)
        << std::hexfloat << actual[0] << ' ' << actual[1] << ' ' << actual[2] << " vs "
        << want[0] << ' ' << want[1] << ' ' << want[2];
    if (expected >= 0) {
        EXPECT_TRUE(same_bits(BvhAccess::ray_hfield(caster, geom, start, dir, expected, actual), expected));
        EXPECT_EQ(std::memcmp(actual, want, sizeof(actual)), 0);
        const mjtNum below = std::nextafter(expected, -1.0);
        const mjtNum clipped = BvhAccess::ray_hfield(caster, geom, start, dir, below, actual);
        EXPECT_TRUE(clipped < 0 || clipped > below);
    }
    return expected;
}

}  // namespace

TEST(MujocoBvhRayCaster, T_MJR_B1_160_HeightFieldFacesAndGridEdgesMatchMjRayHfieldBits)
{
    World w(kHeightFieldWorld);
    ASSERT_NE(w.data, nullptr);
    ms::MujocoBvhRayCaster caster;
    std::string error;
    ASSERT_TRUE(caster.initialize(w.model, w.data, w.body("vehicle"), kMountOrigin, kMountRotation, error)) << error;
    if (fast_walks_expected()) ASSERT_FALSE(BvhAccess::height_fields(caster).front().blocks.empty());
    struct Case { const char* name; mjtNum p[3]; mjtNum v[3]; bool hit; };
    const Case cases[] = {
        {"above", {0.2, -0.4, 4}, {0, 0, -1}, true},
        {"side above base", {-4, 0.25, 0.125}, {1, 0, 0}, true},
        {"side below base top", {4, 0.25, -0.25}, {-1, 0, 0}, true},
        {"along grid line", {3, 0, 2}, {-1, 0, -0.5}, true},
        {"along grid line backwards", {-3, 0, 2}, {1, 0, -0.5}, true},
        {"on cell diagonal", {-1.25, -1.25, 3}, {0, 0, -1}, true},
        {"along cell diagonal", {3, 3, 2}, {-1, -1, -0.5}, true},
        {"through grid vertex", {0, 0, 2}, {0, 0, -1}, true},
        {"starting on base face", {0.2, 0.3, -0.5}, {0, 0, 1}, true},
        {"through base bottom", {0.2, 0.3, -3}, {0, 0, 1}, true},
        {"inside base", {0.2, 0.3, -0.2}, {0, 0, 1}, true},
        {"inside top box", {0.2, 0.3, 0.85}, {0, 0, -1}, true},
        {"outside footprint", {2.5, 2.5, 2}, {0, 0, -1}, false},
        {"above terrain", {0.2, 0.3, 3}, {1, 0, 0}, false},
    };
    for (const auto* name : {"field", "rotated"}) {
        const int geom = w.geom(name);
        const mjtNum* mat = w.data->geom_xmat + 9 * geom;
        const mjtNum* pos = w.data->geom_xpos + 3 * geom;
        for (const auto& sample : cases) {
            SCOPED_TRACE(std::string(name) + " " + sample.name);
            mjtNum start[3], dir[3];
            mju_mulMatVec3(start, mat, sample.p);
            mju_addTo3(start, pos);
            mju_mulMatVec3(dir, mat, sample.v);
            EXPECT_EQ(expect_hfield_bits(w, caster, geom, start, dir) >= 0, sample.hit);
        }
    }
}

TEST(MujocoBvhRayCaster, T_MJR_B1_170_HeightFieldWalkAcrossBlocksMatchesMjRayHfieldBits)
{
    constexpr int rows = 19, cols = 26;
    const auto xml = R"(
<mujoco>
  <asset><hfield name="surface" nrow="19" ncol="26" size="27.1 14.3 4.2 1.1"/></asset>
  <worldbody>
    <geom name="field" type="hfield" hfield="surface" pos="2 -3 1" euler="11 -8 19"/>
    <body name="vehicle"/>
  </worldbody>
</mujoco>
)";
    World w(xml);
    ASSERT_NE(w.data, nullptr);
    std::mt19937 random(20347);
    std::uniform_real_distribution<mjtNum> u(0, 1);
    for (int i = 0; i < rows * cols; ++i) w.model->hfield_data[i] = u(random);
    ms::MujocoBvhRayCaster caster;
    std::string error;
    ASSERT_TRUE(caster.initialize(w.model, w.data, w.body("vehicle"), kMountOrigin, kMountRotation, error)) << error;
    const int geom = w.geom("field");
    int hits = 0;
    for (int i = 0; i < 4000; ++i) {
        SCOPED_TRACE(i);
        const mjtNum start[3] = {80 * u(random) - 40, 48 * u(random) - 24, 19 * u(random) - 7};
        const mjtNum dir[3] = {2 * u(random) - 1, 2 * u(random) - 1, u(random) - 0.6};
        hits += expect_hfield_bits(w, caster, geom, start, dir) >= 0;
    }
    EXPECT_GT(hits, 500);
}

TEST(MujocoBvhRayCaster, T_MJR_B1_180_NearerGeomLimitsHeightFieldInScalarAndPacketCasts)
{
    World w(kHeightFieldWorld);
    ASSERT_NE(w.data, nullptr);
    ms::MujocoBvhRayCaster caster;
    std::string error;
    ASSERT_TRUE(caster.initialize(w.model, w.data, w.body("vehicle"), kMountOrigin, kMountRotation, error)) << error;
    const int terrain = w.geom("field"), cover = w.geom("cover");
    const mjtNum start[3] = {0, 0, 4}, dir[3] = {0, 0, -1};
    const mjtNum ground = mj_rayHfield(w.model, w.data, terrain, start, dir, nullptr);
    ASSERT_GT(ground, 2);
    for (const int count : {1, 9}) {
        std::vector<sa::Ray> rays(count, {{0, 0, 4}, {0, 0, -1}});
        std::vector<sa::RayHit> hits(count);
        ASSERT_TRUE(caster.cast(rays.data(), rays.size(), 10, hits.data(), error)) << error;
        for (const auto& hit : hits) {
            ASSERT_TRUE(hit.hit);
            EXPECT_EQ(hit.object_id, cover);
            EXPECT_LT(hit.distance, ground);
            mjtNum normal[3];
            const mjtNum clipped = BvhAccess::ray_hfield(caster, terrain, start, dir, hit.distance, normal);
            EXPECT_TRUE(clipped < 0 || clipped > hit.distance);
        }
        std::fill(rays.begin(), rays.end(), sa::Ray{{-1, 0, -2}, {0, 0, 1}});
        const mjtNum base_distance = 1.5;
        ASSERT_TRUE(caster.cast(rays.data(), rays.size(), base_distance, hits.data(), error)) << error;
        for (const auto& hit : hits) {
            ASSERT_TRUE(hit.hit);
            EXPECT_EQ(hit.object_id, terrain);
            EXPECT_TRUE(same_bits(hit.distance, base_distance));
        }
    }
}

TEST(MujocoBvhRayCaster, T_MJR_B1_190_NearlyCoplanarHeightFieldRayKeepsMjRayHfieldHit)
{
    World w(R"(
<mujoco>
  <asset><hfield name="surface" nrow="5" ncol="7" size="3 2 4 1"/></asset>
  <worldbody>
    <geom name="field" type="hfield" hfield="surface"/>
    <body name="vehicle"/>
  </worldbody>
</mujoco>)");
    ASSERT_NE(w.data, nullptr);
    // The almost parallel ray projects across the first triangle of cell (0, 1)
    // just behind the origin. MuJoCo can round its returned distance to zero.
    w.model->hfield_data[7] = 0x1.b4999ap-3f;
    w.model->hfield_data[8] = 0x1.6b1c96p-2f;
    w.model->hfield_data[14] = 0x1.1dffaap-1f;
    w.model->hfield_data[15] = 0x1.69ddb4p-1f;
    ms::MujocoBvhRayCaster caster;
    std::string error;
    ASSERT_TRUE(caster.initialize(w.model, w.data, w.body("vehicle"), kMountOrigin, kMountRotation, error)) << error;
    const mjtNum start[3] = {-1.9984470643994776, -0.9098397168474166, 1.5462897798481985};
    const mjtNum dir[3] = {0.69951894809425386, 0.81911200328149913, 1.5495585632817768};
    [[maybe_unused]] const mjtNum distance = expect_hfield_bits(w, caster, w.geom("field"), start, dir);
#if defined(__APPLE__) && defined(__aarch64__) && !defined(mjUSESINGLE)
    if (mj_version() == 3016000) EXPECT_EQ(distance, 0);
#endif
}
