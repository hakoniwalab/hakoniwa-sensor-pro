// The IMU, magnetometer, barometer and GNSS of the "hakoniwa" implementation give,
// bit for bit, the recorded baseline (test/data/imu-gnss-baseline,
// docs/drone-pro-sensors-copy-plan-ja.md).
#include <gtest/gtest.h>

#include <fstream>
#include <string>
#include <vector>

#include "imu_gnss_baseline/imu_gnss_baseline.hpp"

namespace bl = hakoniwa::mujoco_sensors::baseline;

namespace {
std::vector<std::string> read_lines(const std::string& path)
{
    std::vector<std::string> lines;
    std::ifstream in(path);
    for (std::string line; std::getline(in, line);) lines.push_back(line);
    return lines;
}
}  // namespace

TEST(ImuGnssBaseline, SameAsRecorded)
{
    const auto* impl = HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(hakoniwa)();
    if (!impl || !impl->create_imu) {
        GTEST_SKIP() << "this build has no IMU, magnetometer, barometer or GNSS";
    }
    const std::string data = HAKO_IMU_GNSS_BASELINE_DIR;
    for (const auto& c : bl::cases()) {
        for (const auto& motion : bl::motions()) {
            SCOPED_TRACE(bl::file_name(c, motion));
            std::string error;
            const auto actual = bl::run(data + "/config", c, motion, error);
            ASSERT_FALSE(actual.empty()) << error;
            const auto expected = read_lines(data + "/" + bl::file_name(c, motion));
            ASSERT_EQ(actual.size(), expected.size());
            for (std::size_t i = 0; i < actual.size(); ++i) {
                ASSERT_EQ(actual[i], expected[i]) << "sample " << i;
            }
        }
    }
}
