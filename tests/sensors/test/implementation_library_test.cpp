// Opens the shared library of the implementation by name, as a host does, and compares it with the
// implementation linked in: the same sensor types, and the same IMU values and
// ray ranges bit for bit.
// Arguments: the library, an IMU configuration file.
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "hakoniwa/sensor_adapter/host/implementation_loader.hpp"

HAKO_SENSOR_ADAPTER_DECLARE_IMPLEMENTATION(hakoniwa);
#if defined(HAS_RAY_CASTER)
#include <mujoco/mujoco.h>
HAKO_RAY_CASTER_PROVIDER_DECLARE(hakoniwa);
#endif

namespace sa = hakoniwa::sensor_adapter;

namespace {

int failures = 0;

void check(bool condition, const std::string& what)
{
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", what.c_str());
        ++failures;
    }
}

// The IMU values of 3000 steps, one line of numbers per step. One implementation runs to its end before
// the other starts: some draw their random numbers from one sequence of the process.
std::vector<std::array<double, 8>> run_imu(const sa::SensorAdapterImplementation& implementation,
                                           const std::string& config)
{
    sa::ImuAdapterSetup setup;
    setup.config_path = config;
    setup.vehicle_name = "Drone";
    setup.physics_step_ns = 1000000;
    setup.has_random_seed = true;
    setup.random_seed = 9201;
    std::string error;
    const auto imu = implementation.create_imu(setup, error);
    check(imu != nullptr, "the IMU is created " + error);
    std::vector<std::array<double, 8>> values;
    for (int k = 0; imu && k < 3000; ++k) {
        sa::ImuTruth truth;
        truth.sim_time_ns = static_cast<std::uint64_t>(k) * 1000000;
        truth.angular_velocity = {0.5 * std::sin(0.007 * k), -0.3 * std::cos(0.003 * k), 0.2};
        truth.specific_force = {0.8 * std::sin(0.002 * k), 0.0, 9.80665};
        sa::ImuSample s;
        if (!imu->step(truth, s, error)) {
            check(false, "the IMU steps: " + error);
            break;
        }
        values.push_back({s.gyro.updated ? 1.0 : 0.0, s.gyro.value.x, s.gyro.value.y, s.gyro.value.z,
                          s.accel.updated ? 1.0 : 0.0, s.accel.value.x, s.accel.value.y, s.accel.value.z});
    }
    return values;
}

void compare_imu(const sa::SensorAdapterImplementation& opened, const sa::SensorAdapterImplementation& linked,
                 const std::string& config)
{
    const auto a = run_imu(opened, config);
    const auto b = run_imu(linked, config);
    check(a.size() == 3000 && a == b, "the IMU values are the same");
    int measured = 0;
    for (const auto& value : a) {
        measured += value[0] == 1.0 ? 1 : 0;
    }
    check(measured > 0, "the IMU measures");
}

#if defined(HAS_RAY_CASTER)
// The ranges of 360 rays from a body in a room with a box, a plane and a ball.
std::vector<double> run_rays(const sa::RayCasterProvider& provider)
{
    static const char* world_xml = R"(<mujoco><worldbody>
        <geom type="plane" size="20 20 0.1"/><geom type="box" pos="3 0 1" size="0.5 1 1"/>
        <geom type="sphere" pos="-2 2 1" size="0.7"/>
        <body name="vehicle" pos="0 0 1"><freejoint/><geom type="box" size="0.2 0.2 0.05" mass="1"/></body>
        </worldbody></mujoco>)";
    std::vector<double> ranges;
    char message[1000] = "";
    mjVFS vfs;
    mj_defaultVFS(&vfs);
    mj_addBufferVFS(&vfs, "world.xml", world_xml, static_cast<int>(std::string(world_xml).size()));
    mjModel* model = mj_loadXML("world.xml", &vfs, message, sizeof(message));
    mj_deleteVFS(&vfs);
    check(model != nullptr, std::string("the world is loaded: ") + message);
    if (model == nullptr) {
        return ranges;
    }
    mjData* data = mj_makeData(model);
    mj_forward(model, data);
    {
        sa::RayCastWorldSetup setup;
        setup.physics_version = static_cast<std::uint32_t>(mjVERSION_HEADER);
        setup.model = model;
        setup.data = data;
        setup.threads = 1;
        std::string error;
        const auto world = provider.create_world(setup, error);
        sa::RayCasterMount mount;
        mount.body = "vehicle";
        const auto caster = world ? world->create_caster(mount, error) : nullptr;
        check(caster != nullptr, "the ray caster is created " + error);
        std::vector<sa::Ray> rays(360);
        std::vector<sa::RayHit> hits(rays.size());
        for (std::size_t i = 0; i < rays.size(); ++i) {
            const double angle = static_cast<double>(i) * 3.14159265358979 / 180.0;
            rays[i].direction = {std::cos(angle) * 0.98, std::sin(angle) * 0.98, -0.19899748742132};
        }
        check(caster && caster->cast(rays.data(), rays.size(), 30.0, hits.data(), error), "the rays are cast " + error);
        for (const auto& hit : hits) {
            ranges.push_back(hit.hit ? hit.distance : -1.0);
        }
    }
    mj_deleteData(data);
    mj_deleteModel(model);
    return ranges;
}
#endif

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 3) {
        std::fprintf(stderr, "usage: %s <library> <IMU configuration>\n", argv[0]);
        return 2;
    }
    const std::string name = "hakoniwa";
    sa::host::ImplementationLoader loader;
    std::string error;
    check(loader.add_library(name, argv[1], error), error);
    const auto* opened = loader.find(name, error);
    check(opened != nullptr, "the library is opened: " + error);
    if (opened != nullptr) {
        const auto* linked = HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(hakoniwa)();
        check(opened->adapters != linked, "the table is the library's own");
        check(sa::provided_sensor_types(*opened->adapters) == sa::provided_sensor_types(*linked), "sensor types");
#if defined(HAS_RAY_CASTER)
        check(opened->ray_caster != nullptr, "ray caster");
        if (opened->ray_caster != nullptr) {
            const auto ranges = run_rays(*opened->ray_caster);
            check(!ranges.empty() && ranges[0] > 2.4 && ranges[0] < 2.7, "the ray ahead hits the box");
            check(ranges == run_rays(*HAKO_RAY_CASTER_PROVIDER_ENTRY(hakoniwa)()), "the ranges are the same");
        }
#endif
#if defined(HAS_HOST_MODEL)
        check(opened->host_model != nullptr && opened->host_model->create_force_torque_vibration != nullptr,
              "host model");
#endif
        compare_imu(*opened->adapters, *linked, argv[2]);
    }
    if (failures == 0) {
        std::puts("implementation library: OK");
    }
    return failures == 0 ? 0 : 1;
}
