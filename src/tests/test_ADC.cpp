#include "ADCSensor.hpp"
#include "FakeConfig.hpp"
#include "FakeGpiod.hpp"
#include "ForkMain.hpp"
#include "SensorPaths.hpp"
#include "SysfsRedirect.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"
#include "VariantVisitors.hpp"

#include <boost/algorithm/string/case_conv.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/container/flat_map.hpp>
#include <boost/container/flat_set.hpp>
#include <gpiod.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus/match.hpp>
#include <sdbusplus/message.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <optional>
#include <regex>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

// The production main() is renamed so it does not clash with gtest_main; it
// is never called because it creates its own io_context and system bus
// connection and blocks in io.run(). Renaming it also drops its implicit
// "return 0", so -Wreturn-type is silenced for the included file only.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#define main adcSensorMain
#include "../adc/ADCSensorMain.cpp"
#undef main
#pragma GCC diagnostic pop

namespace
{

using namespace std::chrono_literals;
using sysfs_redirect::FakeSysfs;
using thresholds::Direction;
using thresholds::Level;
using thresholds::Threshold;

constexpr const char* configRoot =
    "/xyz/openbmc_project/inventory/system/board/";
constexpr double fastPoll = 0.02;

std::string adcIface()
{
    return configInterfaceName("ADC");
}

SensorBaseConfigMap adcConfig(const std::string& name, uint64_t index)
{
    return {{"Name", name}, {"Index", index}, {"PollRate", fastPoll}};
}

bool near(double a, double b)
{
    return std::fabs(a - b) < 1e-6;
}

// ---------------------------------------------------------------------------
// isAdc and BridgeGpio (no D-Bus)
// ---------------------------------------------------------------------------

TEST(AdcHelperTest, IsAdc_DriverName_OnlyIioHwmonAccepted)
{
    FakeSysfs fake;
    fake.writeFile("/sys/class/hwmon/hwmon0/name", "iio_hwmon\n");
    fake.writeFile("/sys/class/hwmon/hwmon1/name", "tmp75\n");
    fake.makeDirs("/sys/class/hwmon/hwmon2");

    EXPECT_TRUE(isAdc("/sys/class/hwmon/hwmon0"));
    EXPECT_FALSE(isAdc("/sys/class/hwmon/hwmon1"));
    EXPECT_FALSE(isAdc("/sys/class/hwmon/hwmon2")); // no name file
}

TEST(AdcHelperTest, BridgeGpio_LinePresent_DrivenHighAndLow)
{
    fake_gpiod::clear();
    fake_gpiod::add("BRIDGE_A", 0);
    BridgeGpio activeHigh("BRIDGE_A", gpiod::line::ACTIVE_HIGH, 0.1F);
    EXPECT_NO_THROW(activeHigh.set(1));
    EXPECT_NO_THROW(activeHigh.set(0));

    fake_gpiod::add("BRIDGE_B", 0);
    BridgeGpio activeLow("BRIDGE_B", gpiod::line::ACTIVE_LOW, 0.0F);
    EXPECT_NO_THROW(activeLow.set(1));

    // A line that cannot be requested is tolerated.
    fake_gpiod::add("BRIDGE_C", 0).failRequest = true;
    EXPECT_NO_THROW(BridgeGpio("BRIDGE_C", gpiod::line::ACTIVE_HIGH, 0.0F));
}

TEST(AdcHelperTest, BridgeGpio_LineNotFound_ToleratedAndSetIsNoop)
{
    BridgeGpio activeHigh("no_such_gpio_line", gpiod::line::ACTIVE_HIGH, 0.25F);
    BridgeGpio activeLow("no_such_gpio_line", gpiod::line::ACTIVE_LOW, 0.0F);

    EXPECT_EQ(activeHigh.setupTimeMs, 250U);
    EXPECT_EQ(activeLow.setupTimeMs, 0U);
    EXPECT_NO_THROW(activeHigh.set(1));
    EXPECT_NO_THROW(activeLow.set(0));
}

// ---------------------------------------------------------------------------
// D-Bus backed tests
// ---------------------------------------------------------------------------

class AdcTest : public testing::Test
{
  protected:
    void SetUp() override
    {
        conn = test_bus::sharedConnection();
        if (!conn)
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        fake_config::ensureMapper(conn);
        server = std::make_unique<sdbusplus::asio::object_server>(conn, true);
        objects = std::make_unique<fake_config::Objects>(*server);
        fake = std::make_unique<FakeSysfs>();
        cpuPresence.clear();
    }

    void TearDown() override
    {
        if (!conn)
        {
            return;
        }
        sensors.clear();
        cpuPresence.clear();
        test_bus::runFor(io, 50ms);
        objects.reset();
        fake.reset();
    }

    void put(const std::string& path, const std::string& content)
    {
        fake->writeFile(path, content + "\n");
    }

    std::string addAdcHwmon(int idx, const std::vector<std::string>& values)
    {
        const std::string dir = "/sys/class/hwmon/hwmon" + std::to_string(idx);
        put(dir + "/name", "iio_hwmon");
        for (size_t i = 0; i < values.size(); ++i)
        {
            put(dir + "/in" + std::to_string(i + 1) + "_input", values[i]);
        }
        return dir;
    }

    std::shared_ptr<ADCSensor> makeSensor(
        const std::string& path, const std::string& name, double scale = 1.0,
        std::vector<Threshold>&& thresholds = {},
        std::optional<BridgeGpio>&& gpio = std::nullopt)
    {
        return std::make_shared<ADCSensor>(
            path, *server, conn, io, name, std::move(thresholds), scale,
            static_cast<float>(fastPoll), PowerState::always,
            "/xyz/openbmc_project/inventory/system/board/Adc", std::move(gpio),
            defaultSensorNumber, defaultLun);
    }

    void scan(const std::shared_ptr<boost::container::flat_set<std::string>>&
                  changed = nullptr,
              UpdateType type = UpdateType::init)
    {
        createSensors(io, *server, sensors, conn, changed, type);
    }

    bool waitValue(const std::string& name, double expected)
    {
        return test_bus::runUntil(io, [&] {
            auto it = sensors.find(name);
            return it != sensors.end() && it->second != nullptr &&
                   near(it->second->value, expected);
        });
    }

    bool hasSensor(const std::string& name) const
    {
        auto it = sensors.find(name);
        return it != sensors.end() && it->second != nullptr;
    }

    void settle()
    {
        test_bus::runFor(io, 400ms);
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    std::unique_ptr<sdbusplus::asio::object_server> server;
    std::unique_ptr<fake_config::Objects> objects;
    std::unique_ptr<FakeSysfs> fake;
    boost::container::flat_map<std::string, std::shared_ptr<ADCSensor>> sensors;
};

// ---------------------------------------------------------------------------
// ADCSensor
// ---------------------------------------------------------------------------

TEST_F(AdcTest, Poll_RawMillivolts_ConvertedAndRounded)
{
    put("/sys/class/hwmon/hwmon0/in1_input", "1250");
    auto sensor = makeSensor("/sys/class/hwmon/hwmon0/in1_input", "Adc A");

    sensor->setupRead();

    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return near(sensor->value, 1.25); }));
    EXPECT_EQ(sensor->name, "Adc_A");
}

TEST_F(AdcTest, Poll_ScaleFactor_DividesReading)
{
    put("/sys/class/hwmon/hwmon0/in1_input", "1250");
    auto sensor = makeSensor("/sys/class/hwmon/hwmon0/in1_input", "Adc A", 2.0);

    sensor->setupRead();

    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return near(sensor->value, 0.625); }));
}

TEST_F(AdcTest, Poll_GarbageContent_CountsErrors)
{
    put("/sys/class/hwmon/hwmon0/in1_input", "bad");
    auto sensor = makeSensor("/sys/class/hwmon/hwmon0/in1_input", "Adc A");

    sensor->setupRead();

    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->inError(); }));
}

TEST_F(AdcTest, Poll_ValueChanges_FileReopenedEachCycle)
{
    put("/sys/class/hwmon/hwmon0/in1_input", "1000");
    auto sensor = makeSensor("/sys/class/hwmon/hwmon0/in1_input", "Adc A");
    sensor->setupRead();
    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return near(sensor->value, 1.0); }));

    put("/sys/class/hwmon/hwmon0/in1_input", "2000");
    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return near(sensor->value, 2.0); }));
}

TEST_F(AdcTest, Poll_BridgeGpioConfigured_ReadsAfterSetupDelay)
{
    put("/sys/class/hwmon/hwmon0/in1_input", "1500");
    auto sensor = makeSensor(
        "/sys/class/hwmon/hwmon0/in1_input", "Adc A", 1.0, {},
        BridgeGpio("no_such_gpio_line", gpiod::line::ACTIVE_LOW, 0.01F));

    sensor->setupRead();

    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return near(sensor->value, 1.5); }));
}

TEST_F(AdcTest, Poll_HighThresholdCrossed_ChecksThresholds)
{
    put("/sys/class/hwmon/hwmon0/in1_input", "2000");
    auto sensor =
        makeSensor("/sys/class/hwmon/hwmon0/in1_input", "Adc A", 1.0,
                   {Threshold(Level::CRITICAL, Direction::HIGH, 1.5, 0.01)});

    sensor->setupRead();

    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return near(sensor->value, 2.0); }));
}

TEST_F(AdcTest, Destroy_ReadPending_NoCrash)
{
    put("/sys/class/hwmon/hwmon0/in1_input", "1000");
    auto sensor = makeSensor("/sys/class/hwmon/hwmon0/in1_input", "Adc A");
    sensor->setupRead();
    sensor.reset();
    test_bus::runFor(io, 100ms);
    SUCCEED();
}

// ---------------------------------------------------------------------------
// main() in a forked child
// ---------------------------------------------------------------------------

TEST_F(AdcTest, Main_RunsInChild_CreatesSensorsAndHandlesSignals)
{
    addAdcHwmon(0, {"1000"});
    objects->add(configRoot + std::string("AdcMain"), adcIface(),
                 adcConfig("Adc Main", 0));

    auto poke = [&] {
        // A property change on the configuration arms the one second filter
        // timer, which then rescans.
        auto changed = conn->new_signal(
            (configRoot + std::string("AdcMain")).c_str(),
            "org.freedesktop.DBus.Properties", "PropertiesChanged");
        changed.append(adcIface(),
                       std::map<std::string, std::variant<double>>{},
                       std::vector<std::string>{});
        changed.signal_send();
        fork_main::pokeCpuPresence();
        // Removing the configuration interface is a no-op for other paths.
        auto removed = conn->new_signal("/xyz/openbmc_project/inventory",
                                        "org.freedesktop.DBus.ObjectManager",
                                        "InterfacesRemoved");
        removed.append(sdbusplus::message::object_path(
                           configRoot + std::string("AdcMain")),
                       std::vector<std::string>{adcIface()});
        removed.signal_send();
    };
    EXPECT_TRUE(fork_main::run(io, adcSensorMain, 7000ms, poke));
}

// ---------------------------------------------------------------------------
// createSensors
// ---------------------------------------------------------------------------

TEST_F(AdcTest, CreateSensors_NoHwmonDevices_Nothing)
{
    objects->add(configRoot + std::string("Adc1"), adcIface(),
                 adcConfig("Adc1", 0));
    scan();
    settle();
    EXPECT_TRUE(sensors.empty());
}

TEST_F(AdcTest, CreateSensors_AdcHwmon_CreatesMatchingChannels)
{
    addAdcHwmon(0, {"1000", "2000", "3000"});
    // A non-ADC voltage device is ignored.
    put("/sys/class/hwmon/hwmon1/name", "other");
    put("/sys/class/hwmon/hwmon1/in1_input", "9000");

    auto first = adcConfig("Adc1", 0);
    first["ScaleFactor"] = 0.0; // zero is replaced by 1
    first["SensorNumber"] = uint64_t{3};
    first["LUN"] = uint64_t{1};
    objects->add(configRoot + std::string("Adc1"), adcIface(), first);
    auto second = adcConfig("Adc2", 1);
    second["ScaleFactor"] = 2.0;
    objects->add(configRoot + std::string("Adc2"), adcIface(), second);
    // Index 3 has no matching hwmon file; Index missing is reported.
    objects->add(configRoot + std::string("Adc9"), adcIface(),
                 adcConfig("Adc9", 8));
    objects->add(configRoot + std::string("NoIndex"), adcIface(),
                 {{"Name", std::string("NoIndex")}});
    objects->add(configRoot + std::string("Adc1"), adcIface() + ".Thresholds0",
                 {{"Severity", 1.0},
                  {"Direction", std::string("greater than")},
                  {"Value", 2.0}});

    scan();

    EXPECT_TRUE(waitValue("Adc1", 1.0));
    EXPECT_TRUE(waitValue("Adc2", 1.0));
    EXPECT_FALSE(hasSensor("Adc9"));
    EXPECT_EQ(static_cast<Sensor&>(*sensors["Adc1"]).sensorNumber, 3);
    EXPECT_EQ(static_cast<Sensor&>(*sensors["Adc1"]).lun, 1);
}

TEST_F(AdcTest, CreateSensors_ChannelWithoutName_Skipped)
{
    addAdcHwmon(0, {"1000"});
    objects->add(configRoot + std::string("NoName"), adcIface(),
                 {{"Index", uint64_t{0}}});

    scan();
    settle();

    EXPECT_TRUE(sensors.empty());
}

TEST_F(AdcTest, CreateSensors_BridgeGpioConfigurations_AllVariantsParsed)
{
    addAdcHwmon(0, {"1500", "2500"});
    auto first = adcConfig("Adc1", 0);
    objects->add(configRoot + std::string("Adc1"), adcIface(), first);
    objects->add(configRoot + std::string("Adc1"), adcIface() + ".BridgeGpio0",
                 {{"Name", std::string("no_such_gpio")},
                  {"Polarity", std::string("Low")},
                  {"SetupTime", 0.01}});
    // A bridge section without a Name is ignored.
    objects->add(configRoot + std::string("Adc2"), adcIface(),
                 adcConfig("Adc2", 1));
    objects->add(configRoot + std::string("Adc2"), adcIface() + ".BridgeGpio0",
                 {{"Polarity", std::string("High")}});

    scan();

    EXPECT_TRUE(waitValue("Adc1", 1.5));
    EXPECT_TRUE(waitValue("Adc2", 2.5));
}

TEST_F(AdcTest, CreateSensors_CpuRequired_SkippedUntilCpuPresent)
{
    addAdcHwmon(0, {"1000", "2000"});
    auto cpuCfg = adcConfig("CpuAdc", 0);
    cpuCfg["CPURequired"] = uint64_t{1};
    objects->add(configRoot + std::string("Cpu"), adcIface(), cpuCfg);
    objects->add(configRoot + std::string("Plain"), adcIface(),
                 adcConfig("PlainAdc", 1));

    scan();
    EXPECT_TRUE(waitValue("PlainAdc", 2.0));
    EXPECT_FALSE(hasSensor("CpuAdc"));

    cpuPresence[1] = false;
    scan();
    settle();
    EXPECT_FALSE(hasSensor("CpuAdc"));

    cpuPresence[1] = true;
    sensors.clear();
    scan(nullptr, UpdateType::cpuPresenceChange);
    EXPECT_TRUE(waitValue("CpuAdc", 1.0));
    // Channels without CPURequired are not touched by a presence update.
    EXPECT_FALSE(hasSensor("PlainAdc"));
}

TEST_F(AdcTest, CreateSensors_Rescan_OnlyChangedSensorsRecreated)
{
    addAdcHwmon(0, {"1000"});
    objects->add(configRoot + std::string("Adc1"), adcIface(),
                 adcConfig("Adc1", 0));
    scan();
    ASSERT_TRUE(waitValue("Adc1", 1.0));
    std::weak_ptr<ADCSensor> first = sensors["Adc1"];

    auto changed = std::make_shared<boost::container::flat_set<std::string>>();
    changed->insert("/xyz/openbmc_project/sensors/voltage/Other");
    scan(changed);
    settle();
    EXPECT_FALSE(first.expired());

    changed->insert("/xyz/openbmc_project/sensors/voltage/Adc1");
    scan(changed);
    ASSERT_TRUE(test_bus::runUntil(io, [&] {
        return first.expired() && sensors["Adc1"] != nullptr;
    }));
}

// ---------------------------------------------------------------------------
// Must run last: PowerState::on creates the file-static power matches in
// Utils.cpp (bound to the shared connection for the rest of the process).
// ---------------------------------------------------------------------------

class AdcPowerGateTest : public AdcTest
{};

TEST_F(AdcPowerGateTest, HostOff_ReadingsSuppressed)
{
    addAdcHwmon(0, {"1000"});
    setupPowerMatch(conn);
    auto cfg = adcConfig("Adc1", 0);
    cfg["PowerState"] = std::string("On");
    objects->add(configRoot + std::string("Adc1"), adcIface(), cfg);

    scan();

    ASSERT_TRUE(test_bus::runUntil(io, [&] { return hasSensor("Adc1"); }));
    settle();
    EXPECT_TRUE(std::isnan(sensors["Adc1"]->value));
}

} // namespace
