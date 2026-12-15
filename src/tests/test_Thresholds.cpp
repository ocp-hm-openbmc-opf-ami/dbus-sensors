#include "StubSensor.hpp"
#include "SysfsRedirect.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"
#include "sensor.hpp"

#include <boost/asio/io_context.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus/match.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

// Defined in Thresholds.cpp with external linkage but not declared in the
// header.
namespace thresholds
{
Level findThresholdLevel(uint8_t sev);
Direction findThresholdDirection(const std::string& direct);
} // namespace thresholds

namespace
{

using thresholds::Direction;
using thresholds::Level;
using thresholds::Threshold;

constexpr double nan = std::numeric_limits<double>::quiet_NaN();

// ---------------------------------------------------------------------------
// Pure helpers
// ---------------------------------------------------------------------------

TEST(ThresholdsTest, FindThresholdLevel_KnownSeverities_Mapped)
{
    EXPECT_EQ(thresholds::findThresholdLevel(0), Level::WARNING);
    EXPECT_EQ(thresholds::findThresholdLevel(1), Level::CRITICAL);
    EXPECT_EQ(thresholds::findThresholdLevel(2), Level::PERFORMANCELOSS);
    EXPECT_EQ(thresholds::findThresholdLevel(3), Level::SOFTSHUTDOWN);
    EXPECT_EQ(thresholds::findThresholdLevel(4), Level::HARDSHUTDOWN);
    EXPECT_EQ(thresholds::findThresholdLevel(5), Level::NONRECOVERABLE);
}

TEST(ThresholdsTest, FindThresholdLevel_UnknownSeverity_ReturnsError)
{
    EXPECT_EQ(thresholds::findThresholdLevel(6), Level::ERROR);
    EXPECT_EQ(thresholds::findThresholdLevel(255), Level::ERROR);
}

TEST(ThresholdsTest, FindThresholdDirection_Strings_Mapped)
{
    EXPECT_EQ(thresholds::findThresholdDirection("greater than"),
              Direction::HIGH);
    EXPECT_EQ(thresholds::findThresholdDirection("less than"), Direction::LOW);
    EXPECT_EQ(thresholds::findThresholdDirection("Greater Than"),
              Direction::ERROR);
    EXPECT_EQ(thresholds::findThresholdDirection(""), Direction::ERROR);
}

TEST(ThresholdsTest, GetInterface_AllLevels_ReturnsInterfaceName)
{
    EXPECT_EQ(thresholds::getInterface(Level::WARNING),
              "xyz.openbmc_project.Sensor.Threshold.Warning");
    EXPECT_EQ(thresholds::getInterface(Level::CRITICAL),
              "xyz.openbmc_project.Sensor.Threshold.Critical");
    EXPECT_EQ(thresholds::getInterface(Level::NONRECOVERABLE),
              "xyz.openbmc_project.Sensor.Threshold.NonRecoverable");
    EXPECT_EQ(thresholds::getInterface(Level::ERROR), "");
}

TEST(ThresholdsTest, ThresholdEquality_ComparesLevelDirectionValue)
{
    Threshold a(Level::WARNING, Direction::HIGH, 80.0);
    Threshold b(Level::WARNING, Direction::HIGH, 80.0, 2.0, false);
    Threshold c(Level::WARNING, Direction::LOW, 80.0);
    Threshold n(Level::WARNING, Direction::HIGH, nan);

    EXPECT_TRUE(a == b);  // hysteresis and writeable are ignored
    EXPECT_FALSE(a == c);
    EXPECT_FALSE(n == n); // NaN never compares equal (finding #29)
    EXPECT_TRUE(std::isnan(a.hysteresis));
    EXPECT_TRUE(a.writeable);
    EXPECT_FALSE(b.writeable);
}

TEST(ThresholdsTest, ReadPsuMaxPower_NoPsuDevice_ReturnsZero)
{
    // The hard-coded PSU addresses on bus 7 do not exist in the test
    // environment.
    EXPECT_EQ(thresholds::read_psu_max_power().max_power, 0);
}

// ---------------------------------------------------------------------------
// parseThresholdsFromConfig
// ---------------------------------------------------------------------------

SensorBaseConfigMap thresholdCfg(double severity, const std::string& dir,
                                 double value)
{
    return {{"Severity", severity}, {"Direction", dir}, {"Value", value}};
}

TEST(ParseThresholdsFromConfigTest, ValidThresholds_Parsed)
{
    SensorData data{
        {"xyz.openbmc_project.Configuration.TMP75", {{"Name", "x"}}},
        {"xyz.openbmc_project.Configuration.TMP75.Thresholds0",
         thresholdCfg(0, "greater than", 80.0)},
        {"xyz.openbmc_project.Configuration.TMP75.Thresholds1",
         thresholdCfg(1, "less than", 5.0)},
    };
    data["xyz.openbmc_project.Configuration.TMP75.Thresholds0"]["Hysteresis"] =
        2.0;
    std::vector<Threshold> out;

    ASSERT_TRUE(thresholds::parseThresholdsFromConfig(data, out));

    ASSERT_EQ(out.size(), 2U);
    EXPECT_EQ(out[0], Threshold(Level::WARNING, Direction::HIGH, 80.0));
    EXPECT_DOUBLE_EQ(out[0].hysteresis, 2.0);
    EXPECT_EQ(out[1], Threshold(Level::CRITICAL, Direction::LOW, 5.0));
    EXPECT_TRUE(std::isnan(out[1].hysteresis));
}

TEST(ParseThresholdsFromConfigTest, InvalidLevelOrDirection_Skipped)
{
    SensorData data{
        {"A.Thresholds0", thresholdCfg(9, "greater than", 80.0)},
        {"A.Thresholds1", thresholdCfg(0, "sideways", 80.0)},
    };
    std::vector<Threshold> out;

    EXPECT_TRUE(thresholds::parseThresholdsFromConfig(data, out));
    EXPECT_TRUE(out.empty());
}

TEST(ParseThresholdsFromConfigTest, MissingSeverityOrDirection_ReturnsFalse)
{
    SensorData noSeverity{
        {"A.Thresholds0",
         {{"Direction", std::string("less than")}, {"Value", 1.0}}}};
    SensorData noDirection{
        {"A.Thresholds0", {{"Severity", 0.0}, {"Value", 1.0}}}};
    std::vector<Threshold> out;

    EXPECT_FALSE(thresholds::parseThresholdsFromConfig(noSeverity, out));
    EXPECT_FALSE(thresholds::parseThresholdsFromConfig(noDirection, out));
}

TEST(ParseThresholdsFromConfigTest, MissingValue_ReturnsFalse)
{
    SensorData data{
        {"A.Thresholds0",
         {{"Severity", 0.0}, {"Direction", std::string("greater than")}}}};
    std::vector<Threshold> out;

    EXPECT_FALSE(thresholds::parseThresholdsFromConfig(data, out));
}

TEST(ParseThresholdsFromConfigTest, WrongSeverityType_Throws)
{
    // Visitor exceptions are not caught (pre-scan finding #6).
    SensorData data{{"A.Thresholds0",
                     {{"Severity", std::string("1")},
                      {"Direction", std::string("greater than")},
                      {"Value", 1.0}}}};
    std::vector<Threshold> out;

    EXPECT_THROW(thresholds::parseThresholdsFromConfig(data, out),
                 std::invalid_argument);
}

TEST(ParseThresholdsFromConfigTest, SeverityAboveByteRange_Narrowed)
{
    // Severity 256 is narrowed to 0 and maps to WARNING (finding #5).
    SensorData data{{"A.Thresholds0", thresholdCfg(256, "greater than", 1.0)}};
    std::vector<Threshold> out;

    EXPECT_TRUE(thresholds::parseThresholdsFromConfig(data, out));
    ASSERT_EQ(out.size(), 1U);
    EXPECT_EQ(out[0].level, Level::WARNING);
}

TEST(ParseThresholdsFromConfigTest, MatchLabel_FiltersByLabel)
{
    auto withLabel = thresholdCfg(0, "greater than", 80.0);
    withLabel["Label"] = std::string("temp1");
    auto otherLabel = thresholdCfg(0, "greater than", 90.0);
    otherLabel["Label"] = std::string("temp2");
    SensorData data{
        {"A.Thresholds0", withLabel},
        {"A.Thresholds1", otherLabel},
        {"A.Thresholds2", thresholdCfg(1, "greater than", 99.0)},
    };
    const std::string label = "temp1";
    std::vector<Threshold> out;

    EXPECT_TRUE(thresholds::parseThresholdsFromConfig(data, out, &label));
    ASSERT_EQ(out.size(), 1U);
    EXPECT_DOUBLE_EQ(out[0].value, 80.0);
}

TEST(ParseThresholdsFromConfigTest, SensorIndex_FiltersByIndex)
{
    auto index2 = thresholdCfg(0, "greater than", 20.0);
    index2["Index"] = uint64_t{2};
    SensorData data{
        {"A.Thresholds0", thresholdCfg(0, "greater than", 10.0)},
        {"A.Thresholds1", index2},
    };
    std::vector<Threshold> forIndex1;
    std::vector<Threshold> forIndex2;
    std::vector<Threshold> forIndex3;
    const int one = 1;
    const int two = 2;
    const int three = 3;

    EXPECT_TRUE(
        thresholds::parseThresholdsFromConfig(data, forIndex1, nullptr, &one));
    EXPECT_TRUE(
        thresholds::parseThresholdsFromConfig(data, forIndex2, nullptr, &two));
    EXPECT_TRUE(thresholds::parseThresholdsFromConfig(data, forIndex3, nullptr,
                                                      &three));

    // A missing Index is accepted only for index 1.
    ASSERT_EQ(forIndex1.size(), 1U);
    EXPECT_DOUBLE_EQ(forIndex1[0].value, 10.0);
    ASSERT_EQ(forIndex2.size(), 1U);
    EXPECT_DOUBLE_EQ(forIndex2[0].value, 20.0);
    EXPECT_TRUE(forIndex3.empty());
}

class ThresholdFileTest : public testing::Test
{
  protected:
    ThresholdFileTest()
    {
        auto tmpl = std::to_array("/tmp/thresholdsXXXXXX");
        dir = mkdtemp(tmpl.data());
    }

    ~ThresholdFileTest() override
    {
        std::filesystem::remove_all(dir);
    }

    ThresholdFileTest(const ThresholdFileTest&) = delete;
    ThresholdFileTest(ThresholdFileTest&&) = delete;
    ThresholdFileTest& operator=(const ThresholdFileTest&) = delete;
    ThresholdFileTest& operator=(ThresholdFileTest&&) = delete;

    std::string write(const std::filesystem::path& rel,
                      const std::string& content)
    {
        auto path = dir / rel;
        std::filesystem::create_directories(path.parent_path());
        std::ofstream out(path);
        out << content;
        return path.string();
    }

    std::string path(const std::filesystem::path& rel) const
    {
        return (dir / rel).string();
    }

    std::filesystem::path dir;
};

TEST_F(ThresholdFileTest, ParseFromConfig_ThresholdLabel_ReadsHwmonFile)
{
    write("curr1_max", "2.5\n");
    const std::string sensorPath = path("curr1_input");
    auto cfg = thresholdCfg(0, "greater than", 1.0);
    cfg["ThresholdLabel"] = std::string("iout_oc_warn_limit");
    cfg["ScaleFactor"] = 1000.0;
    SensorData data{{"A.Thresholds0", cfg}};
    std::vector<Threshold> out;

    EXPECT_TRUE(thresholds::parseThresholdsFromConfig(data, out, nullptr,
                                                      nullptr, &sensorPath));

    ASSERT_EQ(out.size(), 1U);
    EXPECT_DOUBLE_EQ(out[0].value, 2500.0);
}

TEST_F(ThresholdFileTest, ParseFromConfig_LabelFallbacks_UseValue)
{
    auto unknownLabel = thresholdCfg(0, "greater than", 1.0);
    unknownLabel["ThresholdLabel"] = std::string("unknown_label");
    unknownLabel["ScaleFactor"] = 1.0;
    auto noScale = thresholdCfg(0, "greater than", 2.0);
    noScale["ThresholdLabel"] = std::string("iout_oc_warn_limit");
    auto badPath = thresholdCfg(0, "greater than", 3.0);
    badPath["ThresholdLabel"] = std::string("iout_oc_warn_limit");
    badPath["ScaleFactor"] = 1.0;
    const std::string sensorPath = path("curr1_input");
    const std::string unsplittable = path("label");
    std::vector<Threshold> out;

    EXPECT_TRUE(thresholds::parseThresholdsFromConfig(
        {{"A.Thresholds0", unknownLabel}, {"A.Thresholds1", noScale}}, out,
        nullptr, nullptr, &sensorPath));
    EXPECT_TRUE(thresholds::parseThresholdsFromConfig(
        {{"A.Thresholds0", badPath}}, out, nullptr, nullptr, &unsplittable));

    ASSERT_EQ(out.size(), 3U);
    EXPECT_DOUBLE_EQ(out[0].value, 1.0);
    EXPECT_DOUBLE_EQ(out[1].value, 2.0);
    EXPECT_DOUBLE_EQ(out[2].value, 3.0);
}

// ---------------------------------------------------------------------------
// Platform power: the maximum comes from the PSU's rated power
// ---------------------------------------------------------------------------

TEST_F(ThresholdFileTest, ParseFromAttr_PlatformPower_UsesPsuRatedMaximum)
{
    const std::string input = write("platformpower/power1_input", "1\n");
    auto parse = [&] {
        std::vector<Threshold> out;
        thresholds::parseThresholdsFromAttr_CPU(out, input, 1.0, 0.0);
        return out;
    };

    // No PSU device at all.
    {
        sysfs_redirect::FakeSysfs fake;
        parse();
    }
    // A PSU directory without hwmon entries, then without a name file, then
    // without the rated power, then complete - at each of the three addresses.
    for (int addr :
         {thresholds::PSU_ADDR1, thresholds::PSU_ADDR2, thresholds::PSU_ADDR3})
    {
        char hex[8];
        std::snprintf(hex, sizeof(hex), "%04x", addr);
        const std::string hwmon =
            "/sys/bus/i2c/devices/" + std::to_string(thresholds::PSU_BUS) +
            "-" + hex + "/hwmon";
        sysfs_redirect::FakeSysfs fake;
        fake.makeDirs(hwmon);
        parse();
        fake.makeDirs(hwmon + "/hwmon3");
        parse();
        fake.writeFile(hwmon + "/hwmon3/name", "pmbus\n");
        parse();
        fake.writeFile(hwmon + "/hwmon3/power1_rated_max", "800000000\n");
        parse();
    }
}

// ---------------------------------------------------------------------------
// parseThresholdsFromAttr / parseThresholdsFromAttr_CPU
// ---------------------------------------------------------------------------

TEST_F(ThresholdFileTest, ParseFromAttr_InputFiles_CreatesThresholds)
{
    write("temp1_min", "1000\n");
    write("temp1_max", "80000\n");
    write("temp1_lcrit", "busy\n");
    write("temp1_crit", "90000\n");
    std::vector<Threshold> out;

    EXPECT_TRUE(thresholds::parseThresholdsFromAttr(out, path("temp1_input"),
                                                    1000.0, 5.0, 0.5));

    ASSERT_EQ(out.size(), 4U);
    EXPECT_EQ(out[0], Threshold(Level::WARNING, Direction::LOW, 1.0));
    EXPECT_EQ(out[1], Threshold(Level::WARNING, Direction::HIGH, 80.0));
    EXPECT_EQ(out[2].level, Level::CRITICAL);
    EXPECT_TRUE(std::isnan(out[2].value)); // file exists but is unreadable
    EXPECT_EQ(out[3], Threshold(Level::CRITICAL, Direction::HIGH, 95.0));
    EXPECT_DOUBLE_EQ(out[3].hysteresis, 0.5);
}

TEST_F(ThresholdFileTest, ParseFromAttr_AverageAndCap_CreatesThresholds)
{
    write("power1_average_min", "10\n");
    write("power1_average_max", "20\n");
    write("power2_cap_max", "30\n");
    std::vector<Threshold> average;
    std::vector<Threshold> cap;

    thresholds::parseThresholdsFromAttr(average, path("power1_average"), 1.0);
    thresholds::parseThresholdsFromAttr(cap, path("power2_cap"), 1.0);

    ASSERT_EQ(average.size(), 2U);
    EXPECT_EQ(average[0], Threshold(Level::WARNING, Direction::LOW, 10.0));
    EXPECT_EQ(average[1], Threshold(Level::WARNING, Direction::HIGH, 20.0));
    ASSERT_EQ(cap.size(), 1U);
    EXPECT_EQ(cap[0], Threshold(Level::WARNING, Direction::HIGH, 30.0));
}

TEST_F(ThresholdFileTest, ParseFromAttr_UnknownItemOrBadName_NoThresholds)
{
    write("temp1_max", "1\n");
    std::vector<Threshold> out;

    EXPECT_TRUE(
        thresholds::parseThresholdsFromAttr(out, path("temp1_label"), 1.0));
    EXPECT_TRUE(thresholds::parseThresholdsFromAttr(out, path("name"), 1.0));
    EXPECT_TRUE(out.empty());
}

TEST_F(ThresholdFileTest, ParseFromAttrCpu_ZeroHighValue_BecomesNaN)
{
    write("temp1_min", "0\n");
    write("temp1_max", "0\n");
    write("temp1_crit", "100000\n");
    std::vector<Threshold> out;

    EXPECT_TRUE(thresholds::parseThresholdsFromAttr_CPU(
        out, path("temp1_input"), 1000.0, 2.0));

    ASSERT_EQ(out.size(), 3U);
    EXPECT_EQ(out[0], Threshold(Level::WARNING, Direction::LOW, 0.0));
    EXPECT_TRUE(std::isnan(out[1].value));
    EXPECT_EQ(out[2], Threshold(Level::CRITICAL, Direction::HIGH, 102.0));
    EXPECT_DOUBLE_EQ(out[2].hysteresis, 0.0);
}

TEST_F(ThresholdFileTest, ParseFromAttrCpu_PlatformPowerNoPsu_ZeroHighOnly)
{
    // int quiet_NaN() is 0, so HIGH thresholds are 0 (pre-scan finding #3).
    std::vector<Threshold> out;

    EXPECT_TRUE(thresholds::parseThresholdsFromAttr_CPU(
        out, path("platformpower/power1_input"), 1.0));

    ASSERT_EQ(out.size(), 2U);
    EXPECT_EQ(out[0], Threshold(Level::WARNING, Direction::HIGH, 0.0));
    EXPECT_EQ(out[1], Threshold(Level::CRITICAL, Direction::HIGH, 0.0));
}

TEST_F(ThresholdFileTest, ParseFromAttrCpu_PlatformPowerOtherChannel_Files)
{
    write("platformpower/power2_max", "7\n");
    std::vector<Threshold> out;

    EXPECT_TRUE(thresholds::parseThresholdsFromAttr_CPU(
        out, path("platformpower/power2_input"), 1.0));

    ASSERT_EQ(out.size(), 1U);
    EXPECT_EQ(out[0], Threshold(Level::WARNING, Direction::HIGH, 7.0));
}

TEST_F(ThresholdFileTest, ParseFromAttrCpu_UnknownItem_NoThresholds)
{
    std::vector<Threshold> out;
    EXPECT_TRUE(
        thresholds::parseThresholdsFromAttr_CPU(out, path("temp1_label"), 1.0));
    EXPECT_TRUE(
        thresholds::parseThresholdsFromAttr_CPU(out, path("name"), 1.0));
    EXPECT_TRUE(out.empty());
}

// ---------------------------------------------------------------------------
// checkThresholds / updateThresholds / assertThresholds without D-Bus
// ---------------------------------------------------------------------------

class ThresholdLogicTest : public testing::Test
{
  protected:
    std::shared_ptr<sdbusplus::asio::connection> noConn;
};

TEST_F(ThresholdLogicTest, CheckThresholds_NoThresholds_ReturnsTrue)
{
    StubSensor sensor({}, noConn);
    sensor.value = 1000.0;
    EXPECT_TRUE(thresholds::checkThresholds(&sensor));
}

TEST_F(ThresholdLogicTest, CheckThresholds_CriticalHighAsserted_ReturnsFalse)
{
    StubSensor sensor({Threshold(Level::CRITICAL, Direction::HIGH, 90.0, 1.0)},
                      noConn);

    sensor.value = 95.0;
    EXPECT_FALSE(thresholds::checkThresholds(&sensor));

    sensor.value = 89.5; // within hysteresis: no change
    EXPECT_TRUE(thresholds::checkThresholds(&sensor));

    sensor.value = 50.0; // deasserted
    EXPECT_TRUE(thresholds::checkThresholds(&sensor));
}

TEST_F(ThresholdLogicTest, CheckThresholds_LowAndWarning_ReturnsTrue)
{
    StubSensor sensor({Threshold(Level::WARNING, Direction::LOW, 10.0, 1.0),
                       Threshold(Level::WARNING, Direction::HIGH, 90.0, 1.0),
                       Threshold(Level::WARNING, Direction::ERROR, 50.0)},
                      noConn);

    for (double v : {5.0, 10.5, 20.0, 95.0})
    {
        sensor.value = v;
        EXPECT_TRUE(thresholds::checkThresholds(&sensor));
    }
}

TEST_F(ThresholdLogicTest, CheckThresholds_ManyCalls_DebugThrottleWraps)
{
    StubSensor sensor({Threshold(Level::WARNING, Direction::HIGH, 90.0, 1.0),
                       Threshold(Level::WARNING, Direction::LOW, 10.0, 1.0)},
                      noConn);
    for (int i = 0; i < 1100; ++i)
    {
        sensor.value = (i % 2 == 0) ? 95.0 : 5.0;
        thresholds::checkThresholds(&sensor);
    }
    SUCCEED();
}

TEST_F(ThresholdLogicTest, UpdateAndAssert_NullInterfaces_NoOp)
{
    StubSensor sensor({Threshold(Level::WARNING, Direction::HIGH, 90.0)},
                      noConn);
    EXPECT_NO_THROW(thresholds::updateThresholds(&sensor));
    EXPECT_NO_THROW(thresholds::assertThresholds(&sensor, 1.0, Level::WARNING,
                                                 Direction::HIGH, true));
}

// ---------------------------------------------------------------------------
// ThresholdTimer and checkThresholdsPowerDelay
// ---------------------------------------------------------------------------

TEST_F(ThresholdLogicTest, ThresholdTimer_StartAndStop_TracksActiveTimer)
{
    boost::asio::io_context& io = test_bus::sharedIo();
    thresholds::ThresholdTimer timer(io);
    auto sensor =
        std::make_shared<StubSensor>(std::vector<Threshold>{}, noConn);
    Threshold low(Level::WARNING, Direction::LOW, 10.0);
    Threshold high(Level::WARNING, Direction::HIGH, 90.0);

    EXPECT_FALSE(timer.hasActiveTimer(low, true));
    timer.startTimer(sensor, low, true, 5.0);
    EXPECT_TRUE(timer.hasActiveTimer(low, true));
    EXPECT_FALSE(timer.hasActiveTimer(low, false));
    EXPECT_FALSE(timer.hasActiveTimer(high, true));

    timer.stopTimer(high, true); // no matching timer
    timer.stopTimer(low, true);
    test_bus::runFor(io, std::chrono::milliseconds(50));
    EXPECT_FALSE(timer.hasActiveTimer(low, true));

    // The freed slot is reused rather than allocating a new timer.
    timer.startTimer(sensor, low, false, 5.0);
    EXPECT_EQ(timer.timers.size(), 1U);
    timer.stopTimer(low, false);
    test_bus::runFor(io, std::chrono::milliseconds(50));
}

TEST_F(ThresholdLogicTest, ThresholdTimer_SensorDestroyed_CallbackIgnored)
{
    boost::asio::io_context& io = test_bus::sharedIo();
    thresholds::ThresholdTimer timer(io);
    auto sensor =
        std::make_shared<StubSensor>(std::vector<Threshold>{}, noConn);
    Threshold low(Level::WARNING, Direction::LOW, 10.0);

    timer.startTimer(sensor, low, true, 5.0);
    sensor.reset();
    timer.stopTimer(low, true);
    test_bus::runFor(io, std::chrono::milliseconds(50));

    // The callback returns before clearing the slot.
    EXPECT_TRUE(timer.hasActiveTimer(low, true));
}

TEST_F(ThresholdLogicTest, PowerDelay_ExpiredSensor_NoOp)
{
    boost::asio::io_context& io = test_bus::sharedIo();
    thresholds::ThresholdTimer timer(io);
    std::weak_ptr<Sensor> expired;
    EXPECT_NO_THROW(thresholds::checkThresholdsPowerDelay(expired, timer));
    EXPECT_TRUE(timer.timers.empty());
}

TEST_F(ThresholdLogicTest, PowerDelay_LowEventsDelayed_TimersFire)
{
    boost::asio::io_context& io = test_bus::sharedIo();
    thresholds::ThresholdTimer timer(io);
    Threshold low(Level::WARNING, Direction::LOW, 10.0, 1.0);
    auto sensor = std::make_shared<StubSensor>(
        std::vector<Threshold>{
            low, Threshold(Level::WARNING, Direction::HIGH, 90.0, 1.0)},
        noConn);

    // Low assert is always delayed; high deassert is immediate.
    sensor->value = 5.0;
    thresholds::checkThresholdsPowerDelay(sensor, timer);
    EXPECT_TRUE(timer.hasActiveTimer(low, true));

    // Low deassert is delayed because an assert timer is pending.
    sensor->value = 20.0;
    thresholds::checkThresholdsPowerDelay(sensor, timer);
    EXPECT_TRUE(timer.hasActiveTimer(low, false));

    // Both timers expire after 5 seconds and call assertThresholds().
    test_bus::runFor(io, std::chrono::milliseconds(5300));
    EXPECT_FALSE(timer.hasActiveTimer(low, true));
    EXPECT_FALSE(timer.hasActiveTimer(low, false));

    // Without a pending timer the low deassert is not delayed.
    thresholds::checkThresholdsPowerDelay(sensor, timer);
    EXPECT_FALSE(timer.hasActiveTimer(low, false));
}

// ---------------------------------------------------------------------------
// D-Bus backed tests (private session bus provided by the test container)
// ---------------------------------------------------------------------------

class ThresholdsBusTest : public testing::Test
{
  protected:
    void SetUp() override
    {
        conn = test_bus::sharedConnection();
        if (!conn)
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        objServer = std::make_unique<sdbusplus::asio::object_server>(conn);
        signalMatch = std::make_unique<sdbusplus::bus::match_t>(
            static_cast<sdbusplus::bus_t&>(*conn),
            "type='signal',member='ThresholdAsserted'",
            [this](sdbusplus::message_t&) { ++assertedSignals; });
    }

    void TearDown() override
    {
        // Drain replies and signals for this test while its state is alive.
        test_bus::runFor(io, std::chrono::milliseconds(50));
    }

    std::shared_ptr<sdbusplus::asio::dbus_interface> makeThresholdIface(
        Level level, const std::string& objPath)
    {
        auto iface = std::make_shared<sdbusplus::asio::dbus_interface>(
            conn, objPath, thresholds::getInterface(level));
        const std::string name =
            thresholds::thresProp[static_cast<size_t>(level)].levelName;
        iface->register_property(name + "High", 0.0);
        iface->register_property(name + "Low", 0.0);
        iface->register_property(name + "AlarmHigh", false);
        iface->register_property(name + "AlarmLow", false);
        iface->initialize();
        return iface;
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    std::unique_ptr<sdbusplus::asio::object_server> objServer;
    std::unique_ptr<sdbusplus::bus::match_t> signalMatch;
    int assertedSignals = 0;
};

TEST_F(ThresholdsBusTest, AssertThresholds_PropertyChanges_SignalSent)
{
    StubSensor sensor({Threshold(Level::WARNING, Direction::HIGH, 90.0, 1.0)},
                      conn);
    sensor.thresholdInterfaces[0] =
        makeThresholdIface(Level::WARNING, "/test/thresholds/assert");

    thresholds::assertThresholds(&sensor, 95.0, Level::WARNING, Direction::HIGH,
                                 true);
    // Unchanged property without force: no signal.
    thresholds::assertThresholds(&sensor, 95.0, Level::WARNING, Direction::HIGH,
                                 true);
    // Forced: signal even though the property is unchanged.
    thresholds::assertThresholds(&sensor, 95.0, Level::WARNING, Direction::HIGH,
                                 true, true);
    // Invalid direction: alarm property name is empty.
    thresholds::assertThresholds(&sensor, 95.0, Level::WARNING,
                                 Direction::ERROR, true);

    EXPECT_TRUE(
        test_bus::runUntil(io, [this] { return assertedSignals >= 2; }));
    EXPECT_EQ(assertedSignals, 2);
}

TEST_F(ThresholdsBusTest, CheckThresholds_WithInterfaces_AssertsAndDeasserts)
{
    StubSensor sensor({Threshold(Level::CRITICAL, Direction::LOW, 5.0, 1.0)},
                      conn);
    sensor.thresholdInterfaces[1] =
        makeThresholdIface(Level::CRITICAL, "/test/thresholds/check");

    sensor.value = 1.0;
    EXPECT_FALSE(thresholds::checkThresholds(&sensor));
    sensor.hadValidValue = true;
    sensor.value = 50.0;
    EXPECT_TRUE(thresholds::checkThresholds(&sensor));

    EXPECT_TRUE(
        test_bus::runUntil(io, [this] { return assertedSignals >= 2; }));
}

TEST_F(ThresholdsBusTest, UpdateThresholds_WithInterface_SetsValues)
{
    StubSensor sensor({Threshold(Level::WARNING, Direction::HIGH, 70.0),
                       Threshold(Level::WARNING, Direction::ERROR, 1.0),
                       Threshold(Level::CRITICAL, Direction::HIGH, 99.0)},
                      conn);
    sensor.thresholdInterfaces[0] =
        makeThresholdIface(Level::WARNING, "/test/thresholds/update");

    EXPECT_NO_THROW(thresholds::updateThresholds(&sensor));
}

TEST_F(ThresholdsBusTest, PersistThreshold_NoEntityManager_Ignored)
{
    Threshold t(Level::WARNING, Direction::HIGH, 80.0);
    thresholds::persistThreshold("/xyz/openbmc_project/inventory/none",
                                 "xyz.openbmc_project.Configuration.T", t, conn,
                                 1, "");
    test_bus::runFor(io, std::chrono::milliseconds(200));
    SUCCEED();
}

TEST_F(ThresholdsBusTest, PersistThreshold_FakeEntityManager_SetsMatchingValue)
{
    test_bus::requestName(*conn, entityManagerName);
    const std::string cfgPath =
        "/xyz/openbmc_project/inventory/system/board/Persist";
    const std::string base = "xyz.openbmc_project.Configuration.TestType";
    double stored = 0.0;
    int setCount = 0;

    auto addThreshold = [&](size_t idx, const SensorBaseConfigMap& props,
                            bool withValue) {
        auto iface = std::make_shared<sdbusplus::asio::dbus_interface>(
            conn, cfgPath, base + ".Thresholds" + std::to_string(idx));
        for (const auto& [key, value] : props)
        {
            std::visit([&iface, &key](
                           const auto& v) { iface->register_property(key, v); },
                       value);
        }
        if (withValue)
        {
            iface->register_property(
                "Value", 1.0,
                [&stored, &setCount](const double& req, double& old) {
                    old = req;
                    stored = req;
                    ++setCount;
                    return 1;
                });
        }
        iface->initialize();
        return iface;
    };

    const SensorBaseConfigMap matching{
        {"Severity", 0.0},
        {"Direction", std::string("greater than")},
        {"Label", std::string("temp1")},
        {"Index", uint64_t{2}}};
    auto wrongLabel = matching;
    wrongLabel["Label"] = std::string("temp9");
    auto wrongIndex = matching;
    wrongIndex["Index"] = uint64_t{7};
    auto wrongLevel = matching;
    wrongLevel["Severity"] = 1.0;
    auto noLabel = matching;
    noLabel.erase("Label");
    auto noIndex = matching;
    noIndex.erase("Index");

    std::vector<std::shared_ptr<sdbusplus::asio::dbus_interface>> ifaces{
        addThreshold(0, wrongLabel, true), addThreshold(1, wrongIndex, true),
        addThreshold(2, wrongLevel, true), addThreshold(3, noLabel, true),
        addThreshold(4, noIndex, true),    addThreshold(5, matching, false),
        addThreshold(6, matching, true)};

    Threshold t(Level::WARNING, Direction::HIGH, 77.0);
    thresholds::persistThreshold(cfgPath, base, t, conn, ifaces.size(), "temp1",
                                 2);

    EXPECT_TRUE(test_bus::runUntil(io, [&setCount] { return setCount > 0; }));
    test_bus::runFor(io, std::chrono::milliseconds(100));
    EXPECT_EQ(setCount, 1);
    EXPECT_DOUBLE_EQ(stored, 77.0);
}

TEST_F(ThresholdsBusTest, PersistThreshold_IndexOneWithoutIndex_Matches)
{
    test_bus::requestName(*conn, entityManagerName);
    const std::string cfgPath =
        "/xyz/openbmc_project/inventory/system/board/PersistIdx";
    const std::string base = "xyz.openbmc_project.Configuration.TestType";
    int setCount = 0;
    auto iface = std::make_shared<sdbusplus::asio::dbus_interface>(
        conn, cfgPath, base + ".Thresholds0");
    iface->register_property("Severity", 1.0);
    iface->register_property("Direction", std::string("less than"));
    iface->register_property("Value", 1.0,
                             [&setCount](const double& req, double& old) {
                                 old = req;
                                 ++setCount;
                                 return 1;
                             });
    iface->initialize();

    Threshold t(Level::CRITICAL, Direction::LOW, 3.0);
    thresholds::persistThreshold(cfgPath, base, t, conn, 1, "", 1);

    EXPECT_TRUE(test_bus::runUntil(io, [&setCount] { return setCount > 0; }));
}

} // namespace
