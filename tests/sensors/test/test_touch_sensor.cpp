// The touch sensor against its specification (hakoniwa-sensor-adapter docs/spec/touch.md),
// with the truth given by the test.
#include <gtest/gtest.h>

#include <cstdint>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "hakoniwa/mujoco_sensors/touch_sensor_adapter.hpp"

namespace sa = hakoniwa::sensor_adapter;
namespace ms = hakoniwa::mujoco_sensors;

namespace {

constexpr std::uint64_t kStepNs = 2'000'000;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

// 500 Hz: a sample at every step. Pressed from 2 mm, released below 1 mm.
const std::string kTravel = R"({"type":"touch","update_rate":500,"measure":"travel",
    "threshold":{"press":0.002,"release":0.001}})";
// 200 Hz: 5 ms is 2.5 steps, rounded to 3. One threshold.
const std::string kForce = R"({"type":"touch","update_rate":200,"measure":"force","threshold":{"press":2}})";

std::unique_ptr<sa::ITouchSensorAdapter> create(const std::string& json, bool travel, bool force, std::string& error)
{
    const auto* info = ::testing::UnitTest::GetInstance()->current_test_info();
    const std::string path = ::testing::TempDir() + "/touch_" + info->name() + ".json";
    std::ofstream(path) << json;
    sa::TouchAdapterSetup setup;
    setup.config_path = path;
    setup.physics_step_ns = kStepNs;
    setup.provides_travel = travel;
    setup.provides_force = force;
    return ms::create_touch_sensor_adapter(setup, error);
}

struct Touch {
    std::unique_ptr<sa::ITouchSensorAdapter> adapter;
    std::string error;
    sa::TouchSample out;

    explicit Touch(const std::string& json, bool travel = true, bool force = true)
    {
        adapter = create(json, travel, force, error);
        if (adapter == nullptr) throw std::runtime_error(error);
    }
    bool step(std::uint64_t k, double travel, double force)
    {
        error.clear();
        return adapter->step({k * kStepNs, travel, force}, out, error);
    }
    std::vector<double> log() const
    {
        std::vector<double> values;
        adapter->log_values(values);
        return values;
    }
};

}  // namespace

// [TCH-ADP-010] [TCH-ADP-210] [TCH-ADP-230] A button: travel with hysteresis, no force reported.
TEST(TouchSensor, TravelPressesAndReleasesAtTheThresholds)
{
    Touch touch(kTravel);
    const struct { double travel; bool pressed; } steps[] = {
        {0.0015, false},  // between the thresholds before the first press: released
        {0.0019999, false}, {0.002, true},  // exactly at press
        {0.0015, true}, {0.001, true},      // exactly at release: still pressed
        {0.0009999, false}, {0.0015, false}, {0.003, true}, {-0.001, false}};
    std::uint64_t k = 0;
    for (const auto& s : steps) {
        ASSERT_TRUE(touch.step(k++, s.travel, 7.0)) << touch.error;
        EXPECT_EQ(touch.out.pressed, s.pressed) << s.travel;
        EXPECT_TRUE(touch.out.updated);
        EXPECT_FALSE(touch.out.has_force);
        EXPECT_EQ(touch.out.force, 0.0);
    }
}

// [TCH-ADP-010] [TCH-ADP-210] [TCH-ADP-230] [TCH-ADP-320] A contact: the force is reported, and one threshold
// serves both ways when release is omitted.
TEST(TouchSensor, ForceIsReportedAndReleaseDefaultsToPress)
{
    Touch touch(kForce, false, true);
    std::uint64_t k = 0;
    for (const double force : {1.0, 2.0, 1.99, 2.5}) {
        for (int i = 0; i < 3; ++i) {
            ASSERT_TRUE(touch.step(k++, 9.0, force)) << touch.error;
        }
        EXPECT_TRUE(touch.out.has_force);
        EXPECT_EQ(touch.out.force, force);
        EXPECT_EQ(touch.out.pressed, force >= 2.0) << force;
    }
}

// [TCH-ADP-120] [TCH-ADP-220] Samples on every third step from 0; what happens in between is not seen.
TEST(TouchSensor, SamplesOnThePeriodAndHoldsInBetween)
{
    Touch touch(kForce, false, true);
    const double forces[] = {1.0, 5.0, kInf, 1.5, 5.0, 5.0, 3.0, 0.0, 0.0, 0.0};
    const double held[] = {1.0, 1.0, 1.0, 1.5, 1.5, 1.5, 3.0, 3.0, 3.0, 0.0};
    for (std::uint64_t k = 0; k < 10; ++k) {
        ASSERT_TRUE(touch.step(k, 0.0, forces[k])) << touch.error;
        EXPECT_EQ(touch.out.updated, k % 3 == 0) << k;
        EXPECT_EQ(touch.out.sample_time_ns, (k - k % 3) * kStepNs) << k;
        EXPECT_EQ(touch.out.force, held[k]) << k;
        EXPECT_EQ(touch.out.pressed, held[k] >= 2.0) << k;
    }
}

// [TCH-ADP-120] A rate above the physics rate gives one sample per step.
TEST(TouchSensor, PeriodIsAtLeastOneStep)
{
    Touch touch(R"({"type":"touch","update_rate":100000,"measure":"travel","threshold":{"press":1}})");
    for (std::uint64_t k = 0; k < 5; ++k) {
        ASSERT_TRUE(touch.step(k, 0.0, 0.0)) << touch.error;
        EXPECT_TRUE(touch.out.updated);
    }
}

// [TCH-ADP-110] [TCH-ADP-240] A wrong time and a value that is not finite are errors that change nothing.
TEST(TouchSensor, ErrorsLeaveTheStateUnchanged)
{
    Touch touch(kTravel);
    ASSERT_TRUE(touch.step(0, 0.002, 0.0)) << touch.error;
    const auto before = touch.log();
    for (const std::uint64_t wrong : {std::uint64_t{0}, std::uint64_t{2}}) {
        EXPECT_FALSE(touch.step(wrong, 0.0, 0.0));
        EXPECT_FALSE(touch.error.empty());
    }
    for (const double value : {kNan, kInf, -kInf}) {
        EXPECT_FALSE(touch.step(1, value, 0.0));
        EXPECT_FALSE(touch.error.empty());
    }
    EXPECT_EQ(touch.log(), before);
    ASSERT_TRUE(touch.step(1, 0.0015, 0.0)) << touch.error;  // the time did not advance, the press is kept
    EXPECT_TRUE(touch.out.pressed);
}

// [TCH-ADP-130] Reset: time 0 and released, as at creation.
TEST(TouchSensor, ResetReturnsToTheStateAtCreation)
{
    Touch touch(kTravel);
    ASSERT_TRUE(touch.step(0, 0.003, 0.0) && touch.step(1, 0.0015, 0.0)) << touch.error;
    ASSERT_TRUE(touch.out.pressed);
    ASSERT_TRUE(touch.adapter->reset(touch.error)) << touch.error;
    ASSERT_TRUE(touch.step(0, 0.0015, 0.0)) << touch.error;
    EXPECT_FALSE(touch.out.pressed);
    EXPECT_EQ(touch.out.sample_time_ns, 0u);
}

// [TCH-ADP-330] The log has both truths at the last sample; one the host does not provide is 0.
TEST(TouchSensor, LogsTheTruthAndThePressAtTheLastSample)
{
    Touch both(kTravel);
    const auto& columns = both.adapter->log_columns();
    ASSERT_EQ(columns.size(), 3u);
    EXPECT_EQ(columns[0].name, "true_travel");
    EXPECT_EQ(columns[0].unit, "m");
    EXPECT_EQ(columns[1].name, "true_force");
    EXPECT_EQ(columns[1].unit, "N");
    EXPECT_EQ(columns[2].name, "pressed");
    ASSERT_TRUE(both.step(0, 0.002, 7.0)) << both.error;
    EXPECT_EQ(both.log(), (std::vector<double>{0.002, 7.0, 1.0}));

    Touch force_only(kForce, false, true);
    ASSERT_TRUE(force_only.step(0, 9.0, 1.0) && force_only.step(1, 9.0, 5.0)) << force_only.error;
    EXPECT_EQ(force_only.log(), (std::vector<double>{0.0, 1.0, 0.0}));
}

// [TCH-ADP-020] The definition measures something the host does not provide.
TEST(TouchSensor, RefusesATruthTheHostDoesNotProvide)
{
    std::string error;
    EXPECT_EQ(create(kTravel, false, true, error), nullptr);
    EXPECT_FALSE(error.empty());
    error.clear();
    EXPECT_EQ(create(kForce, true, false, error), nullptr);
    EXPECT_FALSE(error.empty());
}

// [TCH-ADP-310] [TCH-ADP-320] The keys, and every definition that creation refuses.
TEST(TouchSensor, RefusesWrongDefinitions)
{
    std::string error;
    EXPECT_NE(create(R"({"$schema":"s","type":"touch","update_rate":500,"measure":"travel","threshold":{"press":1,"release":1}})",
                     true, true, error), nullptr) << error;
    const std::string head = R"({"type":"touch","update_rate":500,"measure":"travel")";
    const std::string wrong[] = {
        head + "}",
        head + R"(,"threshold":{"release":1}})",
        head + R"(,"threshold":{"press":1},"delay":1})",
        head + R"(,"threshold":{"press":1,"extra":1}})",
        head + R"(,"threshold":{"press":0}})",
        head + R"(,"threshold":{"press":-1}})",
        head + R"(,"threshold":{"press":1e999}})",
        head + R"(,"threshold":{"press":1,"release":0}})",
        head + R"(,"threshold":{"press":1,"release":2}})",
        head + R"(,"threshold":{"press":1,"release":1e999}})",
        R"({"type":"touch","measure":"travel","threshold":{"press":1}})",
        R"({"type":"touch","update_rate":500,"threshold":{"press":1}})",
        R"({"type":"touch","update_rate":500,"measure":"pressure","threshold":{"press":1}})"};
    for (const auto& json : wrong) {
        error.clear();
        EXPECT_EQ(create(json, true, true, error), nullptr) << json;
        EXPECT_FALSE(error.empty()) << json;
    }
}

TEST(TouchSensor, Capabilities)
{
    const auto c = Touch(kTravel).adapter->capabilities();
    EXPECT_TRUE(c.travel && c.force && c.hysteresis && c.deterministic_with_seed && c.thread_safe_across_instances);
}
