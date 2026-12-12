// The IMU, magnetometer, barometer and GNSS of the "hakoniwa" implementation give,
// bit for bit, the recorded baseline (test/data/imu-gnss-baseline); on Windows within a tiny tolerance (below).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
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

#if defined(_WIN32)
// The Windows C runtime's sin, cos, atan2, ... may differ from glibc's and macOS's in the
// last bits, so on Windows the numbers ("%a" fields) agree within this relative tolerance
// (measured: at most 3e-14 in absolute terms); every other field still matches exactly.
constexpr double kWindowsTolerance = 1e-12;

std::vector<std::string> split(const std::string& line)
{
    std::vector<std::string> fields;
    std::stringstream in(line);
    for (std::string field; std::getline(in, field, ',');) fields.push_back(field);
    return fields;
}

bool is_hex_float(const std::string& field)
{
    return field.find("0x") != std::string::npos;
}

::testing::AssertionResult same_within_tolerance(const std::string& actual, const std::string& expected)
{
    const auto a = split(actual);
    const auto e = split(expected);
    if (a.size() != e.size()) return ::testing::AssertionFailure() << actual << " vs " << expected;
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (a[i] == e[i]) continue;
        if (!is_hex_float(a[i]) || !is_hex_float(e[i])) {
            return ::testing::AssertionFailure() << "field " << i << ": " << actual << " vs " << expected;
        }
        const double x = std::strtod(a[i].c_str(), nullptr);
        const double y = std::strtod(e[i].c_str(), nullptr);
        if (std::fabs(x - y) > kWindowsTolerance * std::max(1.0, std::fabs(y))) {
            return ::testing::AssertionFailure() << "field " << i << ": " << actual << " vs " << expected;
        }
    }
    return ::testing::AssertionSuccess();
}
#endif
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
#if defined(_WIN32)
                ASSERT_TRUE(same_within_tolerance(actual[i], expected[i])) << "sample " << i;
#else
                ASSERT_EQ(actual[i], expected[i]) << "sample " << i;
#endif
            }
        }
    }
}
