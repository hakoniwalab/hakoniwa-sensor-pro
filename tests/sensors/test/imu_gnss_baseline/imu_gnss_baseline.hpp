#pragma once

// IMU, magnetometer, barometer and GNSS baseline (test/data/imu-gnss-baseline).
//
// The outputs of the "hakoniwa" implementation's IMU, magnetometer, barometer
// and GNSS for fixed configurations, motions and random seeds, written as text
// with every number in hexadecimal floating point ("%a"), so two runs compare
// bit for bit. record_imu_gnss_baseline writes the files from the build at hand;
// test_imu_gnss_baseline compares the build at hand with the files.
//
// The inputs are analytic functions of the simulation time only: the same
// motion gives the same truth values on every machine.

#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "hakoniwa/sensor_adapter/sensor_adapter_implementation.hpp"

HAKO_SENSOR_ADAPTER_DECLARE_IMPLEMENTATION(hakoniwa);

namespace hakoniwa::mujoco_sensors::baseline {

namespace sa = hakoniwa::sensor_adapter;

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.80665;
constexpr std::uint64_t kStepNs = 1000000;  // 1 ms physics step
constexpr int kSteps = 2000;                // 2 s

// Configurations (test/data/imu-gnss-baseline/config/, the same files as
// src/imu_gnss/sensors/config). "full" turns every error effect on; "small-range" is the IMU
// with only its range set (every other effect at its default). The *-mounted configs are
// not used: through the adapter the mount must be zero (the host applies it).
struct Case {
    const char* name;
    const char* imu_config;
    const char* mag_baro_gps_config;
};
inline const std::vector<Case>& cases()
{
    static const std::vector<Case> value = {
        {"full", "imu-full.json", "mag-baro-gps-full.json"},
        {"small-range", "imu-small-range.json", "mag-baro-gps-full.json"},
    };
    return value;
}

inline const std::vector<std::string>& motions()
{
    static const std::vector<std::string> value = {"static", "rotation", "acceleration", "vibration"};
    return value;
}

struct Truth {
    sa::ImuTruth imu;
    sa::MagTruth mag;
    sa::BaroTruth baro;
    sa::GpsTruth gps;
};

// Rotation of the vehicle (sensor axes in the world, FLU in NWU) as a quaternion
// about a fixed axis; the world-to-sensor quaternion is its conjugate.
inline sa::Quaternion world_to_sensor(double angle, double ax, double ay, double az)
{
    const double n = std::sqrt(ax * ax + ay * ay + az * az);
    const double s = std::sin(angle / 2.0) / (n > 0.0 ? n : 1.0);
    return {std::cos(angle / 2.0), -ax * s, -ay * s, -az * s};
}

// v rotated by q (world vector into sensor axes for a world-to-sensor q).
inline sa::Vector3 rotate(const sa::Quaternion& q, const sa::Vector3& v)
{
    const double tx = 2.0 * (q.y * v.z - q.z * v.y);
    const double ty = 2.0 * (q.z * v.x - q.x * v.z);
    const double tz = 2.0 * (q.x * v.y - q.y * v.x);
    return {v.x + q.w * tx + (q.y * tz - q.z * ty),
            v.y + q.w * ty + (q.z * tx - q.x * tz),
            v.z + q.w * tz + (q.x * ty - q.y * tx)};
}

inline Truth truth_at(const std::string& motion, int step)
{
    const std::uint64_t t_ns = static_cast<std::uint64_t>(step) * kStepNs;  // starts at 0
    const double t = static_cast<double>(t_ns) * 1e-9;
    Truth out;
    sa::Vector3 omega{};             // [rad/s], sensor axes
    sa::Vector3 accel_world{};       // [m/s^2], NWU, without gravity
    sa::Vector3 velocity_world{};    // [m/s], NWU
    sa::Vector3 position_world{};    // [m], NWU
    sa::Quaternion q{};              // world to sensor
    if (motion == "rotation") {
        const sa::Vector3 w{0.3, -0.2, 0.5};
        omega = w;
        const double rate = std::sqrt(w.x * w.x + w.y * w.y + w.z * w.z);
        q = world_to_sensor(rate * t, w.x, w.y, w.z);
    } else if (motion == "acceleration") {
        accel_world = {2.0 * std::sin(0.5 * t), -1.0 * std::cos(0.7 * t), 0.5 * std::sin(1.1 * t)};
        velocity_world = {4.0 * (1.0 - std::cos(0.5 * t)), -1.0 / 0.7 * std::sin(0.7 * t),
                          0.5 / 1.1 * (1.0 - std::cos(1.1 * t))};
        position_world = {4.0 * (t - std::sin(0.5 * t) / 0.5), 1.0 / 0.49 * (std::cos(0.7 * t) - 1.0),
                          0.5 / 1.1 * (t - std::sin(1.1 * t) / 1.1)};
    } else if (motion == "vibration") {
        omega = {0.5 * std::sin(2.0 * kPi * 80.0 * t), 0.25 * std::sin(2.0 * kPi * 80.0 * t + 0.3),
                 0.1 * std::sin(2.0 * kPi * 60.0 * t)};
        accel_world = {3.0 * std::sin(2.0 * kPi * 120.0 * t), 2.0 * std::sin(2.0 * kPi * 95.0 * t),
                       4.0 * std::sin(2.0 * kPi * 150.0 * t)};
    }
    // static: everything zero, level, at the origin.

    const sa::Vector3 gravity{0.0, 0.0, -kGravity};
    const sa::Vector3 specific_world{accel_world.x - gravity.x, accel_world.y - gravity.y, accel_world.z - gravity.z};
    out.imu.sim_time_ns = t_ns;
    out.imu.angular_velocity = omega;
    out.imu.specific_force = rotate(q, specific_world);
    out.imu.orientation_world_to_sensor = q;
    out.imu.gravity_world = gravity;

    const sa::Vector3 field_world{30000.0, -4000.0, -35000.0};  // [nT], NWU (Tokyo-like)
    out.mag.sim_time_ns = t_ns;
    out.mag.magnetic_field_world = field_world;
    out.mag.magnetic_field = rotate(q, field_world);
    out.mag.orientation_world_to_sensor = q;

    out.baro.sim_time_ns = t_ns;
    out.baro.altitude_m = 40.0 + position_world.z;

    out.gps.sim_time_ns = t_ns;
    out.gps.position_nwu = position_world;
    out.gps.velocity_nwu = velocity_world;
    const double lat0 = 35.0, lon0 = 139.0, alt0 = 40.0;
    const double meters_per_deg_lat = 111320.0;
    const double meters_per_deg_lon = 111320.0 * std::cos(lat0 * kPi / 180.0);
    out.gps.position = {lat0 + position_world.x / meters_per_deg_lat,
                        lon0 - position_world.y / meters_per_deg_lon, alt0 + position_world.z};
    return out;
}

inline sa::GeodeticPosition gps_origin() { return {35.0, 139.0, 40.0}; }

// "%a" keeps every bit of a double. The C libraries differ in trailing zeros
// (MSVC "0x1.0068000000000p+15", glibc and macOS "0x1.0068p+15"): drop them, so the
// text is the same everywhere.
inline void put(std::string& line, double value)
{
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%a", value);
    std::string text(buffer);
    const auto dot = text.find('.');
    const auto exponent = text.find('p');
    if (dot != std::string::npos && exponent != std::string::npos && dot < exponent) {
        auto end = exponent;
        while (end > dot + 1 && text[end - 1] == '0') --end;
        if (end == dot + 1) end = dot;
        text.erase(end, exponent - end);
    }
    line += ',';
    line += text;
}
inline void put(std::string& line, std::uint64_t value)
{
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), ",%" PRIu64, value);
    line += buffer;
}
inline void put(std::string& line, const sa::Vector3& v)
{
    put(line, v.x);
    put(line, v.y);
    put(line, v.z);
}

// Runs one configuration and motion; returns the lines of every updated sample
// ("imu-gyro", "imu-accel", "mag", "baro", "gps"), or an empty vector and an error.
inline std::vector<std::string> run(const std::string& config_dir, const Case& c, const std::string& motion,
                                    std::string& error)
{
    const sa::SensorAdapterImplementation* impl = HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(hakoniwa)();
    if (!impl || !impl->create_imu || !impl->create_mag || !impl->create_baro || !impl->create_gps) {
        error = "the hakoniwa implementation has no IMU, magnetometer, barometer or GNSS";
        return {};
    }
    auto setup_common = [&](sa::SensorAdapterSetup& setup, const char* file, std::uint64_t seed) {
        setup.config_path = config_dir + "/" + file;
        setup.vehicle_name = "baseline";
        setup.physics_step_ns = kStepNs;
        setup.has_random_seed = true;
        setup.random_seed = seed;
    };
    sa::ImuAdapterSetup imu_setup;
    setup_common(imu_setup, c.imu_config, 9201);
    sa::MagAdapterSetup mag_setup;
    setup_common(mag_setup, c.mag_baro_gps_config, 9202);
    sa::BaroAdapterSetup baro_setup;
    setup_common(baro_setup, c.mag_baro_gps_config, 9203);
    sa::GpsAdapterSetup gps_setup;
    setup_common(gps_setup, c.mag_baro_gps_config, 9204);
    gps_setup.origin = gps_origin();

    auto imu = impl->create_imu(imu_setup, error);
    if (!imu) return {};
    auto mag = impl->create_mag(mag_setup, error);
    if (!mag) return {};
    auto baro = impl->create_baro(baro_setup, error);
    if (!baro) return {};
    auto gps = impl->create_gps(gps_setup, error);
    if (!gps) return {};

    std::vector<std::string> lines;
    for (int step = 0; step < kSteps; ++step) {
        const Truth truth = truth_at(motion, step);
        sa::ImuSample imu_out;
        sa::MagSample mag_out;
        sa::BaroSample baro_out;
        sa::GpsSample gps_out;
        if (!imu->step(truth.imu, imu_out, error) || !mag->step(truth.mag, mag_out, error) ||
            !baro->step(truth.baro, baro_out, error) || !gps->step(truth.gps, gps_out, error)) {
            return {};
        }
        if (imu_out.gyro.updated) {
            std::string line = "imu-gyro";
            put(line, imu_out.gyro.sample_time_ns);
            put(line, imu_out.gyro.value);
            put(line, static_cast<std::uint64_t>(imu_out.gyro.flags));
            lines.push_back(line);
        }
        if (imu_out.accel.updated) {
            std::string line = "imu-accel";
            put(line, imu_out.accel.sample_time_ns);
            put(line, imu_out.accel.value);
            put(line, static_cast<std::uint64_t>(imu_out.accel.flags));
            lines.push_back(line);
        }
        if (mag_out.updated) {
            std::string line = "mag";
            put(line, mag_out.sample_time_ns);
            put(line, mag_out.value);
            put(line, static_cast<std::uint64_t>(mag_out.flags));
            lines.push_back(line);
        }
        if (baro_out.updated) {
            std::string line = "baro";
            put(line, baro_out.sample_time_ns);
            put(line, baro_out.pressure_pa);
            put(line, baro_out.temperature_c);
            put(line, baro_out.pressure_altitude_m);
            put(line, static_cast<std::uint64_t>(baro_out.flags));
            lines.push_back(line);
        }
        if (gps_out.updated) {
            std::string line = "gps";
            put(line, gps_out.sample_time_ns);
            put(line, gps_out.position.latitude_deg);
            put(line, gps_out.position.longitude_deg);
            put(line, gps_out.position.altitude_m);
            put(line, gps_out.velocity_nwu);
            put(line, gps_out.ground_speed_mps);
            put(line, gps_out.course_deg);
            put(line, static_cast<std::uint64_t>(gps_out.course_valid ? 1 : 0));
            put(line, gps_out.horizontal_accuracy_m);
            put(line, gps_out.vertical_accuracy_m);
            put(line, gps_out.speed_accuracy_mps);
            put(line, static_cast<std::uint64_t>(gps_out.satellites_visible));
            put(line, static_cast<std::uint64_t>(gps_out.fix_type));
            put(line, static_cast<std::uint64_t>(gps_out.flags));
            lines.push_back(line);
        }
    }
    return lines;
}

inline std::string file_name(const Case& c, const std::string& motion)
{
    return std::string(c.name) + "-" + motion + ".txt";
}

}  // namespace hakoniwa::mujoco_sensors::baseline
