#include <gtest/gtest.h>

#include "hakoniwa/mujoco_sensors/lidar_sensor_adapter.hpp"
#include "hakoniwa/mujoco_sensors/mujoco_ray_caster.hpp"
#include "hakoniwa/sensor_adapter/ray_caster_provider.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <vector>

HAKO_RAY_CASTER_PROVIDER_DECLARE(hakoniwa);

namespace sa = hakoniwa::sensor_adapter;
namespace ms = hakoniwa::mujoco_sensors;

namespace {

constexpr std::uint64_t kStepNs = 1000000;
constexpr double kPi = 3.14159265358979323846;

const char* kRoom = R"(
<mujoco>
  <worldbody>
    <geom name="floor" type="plane" size="20 20 0.1"/>
    <geom name="north" type="box" pos="5.1 0 1.5" size="0.1 5.2 1.5"/>
    <geom name="south" type="box" pos="-5.1 0 1.5" size="0.1 5.2 1.5"/>
    <geom name="west" type="box" pos="0 5.1 1.5" size="5.2 0.1 1.5"/>
    <geom name="east" type="box" pos="0 -5.1 1.5" size="5.2 0.1 1.5"/>
    <body name="vehicle" pos="0 0 1">
      <freejoint/>
      <geom name="frame" type="box" size="0.2 0.2 0.05" mass="1"/>
      <site name="lidar"/>
    </body>
  </worldbody>
</mujoco>
)";

class TempConfig {
public:
    explicit TempConfig(const std::string& text)
    {
        static std::uint64_t serial = 0;
        path_ = std::filesystem::temp_directory_path() /
                ("hakoniwa-mujoco-lidar-" + std::to_string(++serial) + ".json");
        std::ofstream(path_) << text;
    }
    ~TempConfig() { std::filesystem::remove(path_); }
    std::string path() const { return path_.string(); }

private:
    std::filesystem::path path_;
};

std::unique_ptr<sa::ILidarSensorAdapter> make(const std::string& text, sa::IRayCaster& caster, std::uint64_t seed = 1)
{
    TempConfig config(text);
    sa::LidarAdapterSetup setup{};
    setup.config_path = config.path();
    setup.ray_caster = &caster;
    setup.physics_step_ns = kStepNs;
    setup.has_random_seed = true;
    setup.random_seed = seed;
    std::string error;
    auto adapter = ms::create_lidar_sensor_adapter(setup, error);
    EXPECT_NE(adapter, nullptr) << error;
    return adapter;
}

double room_range(double azimuth, double north)
{
    const double c = std::cos(azimuth);
    const double s = std::sin(azimuth);
    double distance = std::numeric_limits<double>::infinity();
    if (c > 1e-12) distance = std::min(distance, (5.0 - north) / c);
    if (c < -1e-12) distance = std::min(distance, (-5.0 - north) / c);
    if (s > 1e-12) distance = std::min(distance, 5.0 / s);
    if (s < -1e-12) distance = std::min(distance, -5.0 / s);
    return distance;
}

TEST(Lidar, T_LID_I1_020_MujocoRoomAndMotionDistortion)
{
    // RIS-LID-090
    char message[1000] = "";
    mjSpec* specification = mj_parseXMLString(kRoom, nullptr, message, sizeof(message));
    ASSERT_NE(specification, nullptr) << message;
    mjModel* model = mj_compile(specification, nullptr);
    ASSERT_NE(model, nullptr) << message;
    mjData* data = mj_makeData(model);
    ASSERT_NE(data, nullptr);

    ms::MujocoRayCaster caster;
    std::string error;
    ASSERT_TRUE(caster.initialize(model, data, "lidar", "vehicle", error)) << error;
    const std::string horizontal = R"({"type":"lidar","update_rate":10,"scan_mode":"rotating",
        "scan":{"horizontal":{"samples":360,"min_angle":-3.14159265358979323846,
        "max_angle":3.12413936106985}},"range":{"min":0.1,"max":20}})";
    auto adapter = make(horizontal, caster);
    ASSERT_NE(adapter, nullptr);

    mj_forward(model, data);
    sa::LidarScan scan{};
    for (std::uint64_t step = 0; step < 100; ++step) {
        sa::SensorPoseTruth truth{};
        truth.sim_time_ns = step * kStepNs;
        ASSERT_TRUE(adapter->step(truth, scan, error)) << error;
    }
    ASSERT_TRUE(scan.updated);
    for (std::uint32_t h = 0; h < 360; ++h) {
        const double azimuth = -kPi + h * kPi / 180.0;
        // From the centre, the first wall is 5 / max(|cos az|, |sin az|).
        const double expected = 5.0 / std::max(std::fabs(std::cos(azimuth)), std::fabs(std::sin(azimuth)));
        EXPECT_NEAR(scan.ranges[h], expected, 1e-5) << "column " << h;
    }

    ASSERT_TRUE(adapter->reset(error)) << error;
    for (std::uint64_t step = 0; step < 100; ++step) {
        data->qpos[0] = 10.0 * static_cast<double>(step) * 0.001;
        mj_forward(model, data);
        sa::SensorPoseTruth truth{};
        truth.sim_time_ns = step * kStepNs;
        ASSERT_TRUE(adapter->step(truth, scan, error)) << error;
    }
    ASSERT_TRUE(scan.updated);
    for (std::uint32_t h = 0; h < 360; ++h) {
        // Spec: column h is cast at floor(h * P / H), with P = 100 and H = 360.
        const std::uint32_t cast_step = h * 100u / 360u;
        const double north = 10.0 * static_cast<double>(cast_step) * 0.001;
        const double azimuth = -kPi + h * kPi / 180.0;
        EXPECT_NEAR(scan.ranges[h], room_range(azimuth, north), 1e-5) << "column " << h;
    }

    const std::string three_dimensional = R"({"type":"lidar","update_rate":1000,"scan_mode":"instant",
        "scan":{"horizontal":{"samples":4,"min_angle":-3.14159265358979323846,
        "max_angle":1.5707963267948966},"vertical":{"samples":8,
        "min_angle":-0.3490658503988659,"max_angle":0.3490658503988659}},
        "range":{"min":0.1,"max":20}})";
    data->qpos[0] = 0.0;
    mj_forward(model, data);
    auto lidar_3d = make(three_dimensional, caster);
    ASSERT_NE(lidar_3d, nullptr);
    sa::SensorPoseTruth truth{};
    ASSERT_TRUE(lidar_3d->step(truth, scan, error)) << error;
    ASSERT_TRUE(scan.updated);
    ASSERT_EQ(scan.vertical_count, 8u);
    ASSERT_EQ(scan.horizontal_count, 4u);
    for (std::uint32_t row = 0; row < 8; ++row) {
        const double elevation = (-20.0 + row * (40.0 / 7.0)) * kPi / 180.0;
        for (std::uint32_t h = 0; h < 4; ++h) {
            const double azimuth = -kPi + h * kPi / 2.0;
            const double wall = 5.0 /
                (std::cos(elevation) * std::max(std::fabs(std::cos(azimuth)), std::fabs(std::sin(azimuth))));
            double expected = wall;
            if (elevation < 0.0) {
                // The sensor is 1 m high: the floor is 1 / sin(-el) metres along the ray.
                expected = std::min(expected, 1.0 / std::sin(-elevation));
            }
            EXPECT_NEAR(scan.ranges[row * 4 + h], expected, 1e-5)
                << "row " << row << ", column " << h;
        }
    }

    mj_deleteData(data);
    mj_deleteModel(model);
    mj_deleteSpec(specification);
}

class RayThreadSetting {
public:
    RayThreadSetting()
    {
        if (const char* value = std::getenv("HAKO_RAY_CAST_THREADS")) previous_ = value;
    }

    ~RayThreadSetting() { set(previous_ ? previous_->c_str() : nullptr); }

    static void set(const char* value)
    {
#ifdef _WIN32
        _putenv_s("HAKO_RAY_CAST_THREADS", value ? value : "");
#else
        if (value) setenv("HAKO_RAY_CAST_THREADS", value, 1);
        else unsetenv("HAKO_RAY_CAST_THREADS");
#endif
    }

private:
    std::optional<std::string> previous_;
};

struct ScanBytes {
    // Store fields individually so the comparison is independent of padding and pointer values.
    std::vector<char> values, timing;

    template<class T>
    static void append(std::vector<char>& dst, const T& value)
    {
        const auto* begin = reinterpret_cast<const char*>(&value);
        dst.insert(dst.end(), begin, begin + sizeof(T));
    }

    explicit ScanBytes(const sa::LidarScan& scan)
    {
        append(values, scan.flags);
        append(values, scan.point_count);
        append(timing, scan.sample_time_ns);
        append(timing, scan.pose_at_end.sim_time_ns);
        append(timing, scan.scan_time);
        append(timing, scan.time_increment);
        const auto size = static_cast<std::size_t>(scan.horizontal_count) * scan.vertical_count;
        for (std::size_t i = 0; i < size; ++i) {
            append(values, scan.ranges[i]);
            append(values, scan.intensities[i]);
        }
        for (std::size_t i = 0; i < scan.point_count; ++i) {
            const auto& p = scan.points[i];
            append(values, p.x);
            append(values, p.y);
            append(values, p.z);
            append(values, p.intensity);
            append(values, p.ring);
            append(values, p.object_id);
            append(timing, p.time_offset);
        }
    }
};

TEST(Lidar, SeededScansMatchAcrossProviderThreadsAndColumnSchedules)
{
    char message[1000] = "";
    std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(mj_parseXMLString(kRoom, nullptr, message, sizeof(message)), mj_deleteSpec);
    ASSERT_NE(spec, nullptr) << message;
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_compile(spec.get(), nullptr), mj_deleteModel);
    ASSERT_NE(model, nullptr);
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
    ASSERT_NE(data, nullptr);
    mj_forward(model.get(), data.get());

    const RayThreadSetting restore_threads;
    const auto* provider = HAKO_RAY_CASTER_PROVIDER_ENTRY(hakoniwa)();
    const sa::RayCastWorldSetup world_setup{sa::RayCastPhysics::kMujoco, mjVERSION_HEADER, model.get(), data.get()};
    sa::RayCasterMount mount;
    mount.body = "vehicle";
    std::vector<ScanBytes> reference;
    for (const bool rotating : {true, false}) {
        for (const std::uint64_t period : {2, 5}) {
            std::vector<ScanBytes> schedule_reference;
            for (const char* threads : {"1", "4", "12"}) {
                SCOPED_TRACE(threads);
                SCOPED_TRACE(period);
                SCOPED_TRACE(rotating);
                RayThreadSetting::set(threads);
                std::string error;
                auto world = provider->create_world(world_setup, error);
                ASSERT_NE(world, nullptr) << error;
                auto caster = world->create_caster(mount, error);
                ASSERT_NE(caster, nullptr) << error;
                const std::string config = std::string(R"({"type":"lidar","scan_mode":")") +
                    (rotating ? "rotating" : "instant") + R"(","update_rate":)" + std::to_string(1000 / period) +
                    R"(,"scan":{"horizontal":{"samples":181,"min_angle":-1,"max_angle":1},
                    "vertical":{"samples":65,"min_angle":-0.2,"max_angle":0.2}},
                    "range":{"min":0.1,"max":5.75,"resolution":0.002},
                    "accuracy":[{"range":{"min":0.1,"max":5.75},"stddev":0.05}]})";
                auto adapter = make(config, *caster);
                ASSERT_NE(adapter, nullptr);
                EXPECT_TRUE(adapter->capabilities().deterministic_with_seed);
                auto step = [&](sa::ILidarSensorAdapter& lidar, std::uint64_t index) {
                    sa::SensorPoseTruth truth{};
                    truth.sim_time_ns = index * kStepNs;
                    sa::LidarScan scan{};
                    EXPECT_TRUE(world->begin_step(error)) << error;
                    EXPECT_TRUE(lidar.step(truth, scan, error)) << error;
                    return scan;
                };
                std::vector<ScanBytes> scans;
                const auto collect = [&](sa::ILidarSensorAdapter& lidar, std::uint64_t first) {
                    sa::LidarScan scan{};
                    for (auto i = first; i < first + period; ++i) {
                        scan = step(lidar, i);
                        if (scan.updated) break;
                    }
                    return scan;
                };
                for (std::uint64_t i = 0; i < 2 * period; ++i) {
                    const auto scan = step(*adapter, i);
                    if (scan.updated) scans.emplace_back(scan);
                }
                ASSERT_EQ(scans.size(), 2u);
                EXPECT_TRUE(scans[0].values != scans[1].values);

                step(*adapter, 2 * period);  // Also exercises reset during a rotating scan.
                ASSERT_TRUE(adapter->reset(error)) << error;
                const auto reset = collect(*adapter, 0);
                ASSERT_TRUE(reset.updated);
                const ScanBytes reset_bytes(reset);
                EXPECT_TRUE(reset_bytes.values == scans[0].values);
                EXPECT_TRUE(reset_bytes.timing == scans[0].timing);

                if (schedule_reference.empty()) schedule_reference = scans;
                if (reference.empty()) reference = scans;
                for (std::size_t i = 0; i < scans.size(); ++i) {
                    EXPECT_TRUE(scans[i].values == schedule_reference[i].values);
                    EXPECT_TRUE(scans[i].timing == schedule_reference[i].timing);
                    // A different schedule changes the sample times, while the static scene gives the same returns.
                    EXPECT_TRUE(scans[i].values == reference[i].values);
                }
            }
        }
    }
}

}  // namespace
