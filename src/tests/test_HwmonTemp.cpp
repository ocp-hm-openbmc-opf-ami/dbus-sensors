#include "FakeConfig.hpp"
#include "ForkMain.hpp"
#include "HwmonTempSensor.hpp"
#include "SensorPaths.hpp"
#include "SysfsRedirect.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"
#include "VariantVisitors.hpp"

#include <systemd/sd-bus.h>

#include <boost/algorithm/string/replace.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/container/flat_map.hpp>
#include <boost/container/flat_set.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus/match.hpp>
#include <sdbusplus/message.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <iostream>
#include <memory>
#include <optional>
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
#define main hwmonTempMain
#include "../hwmon-temp/HwmonTempMain.cpp"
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

std::string cfgIface(const std::string& type)
{
    return configInterfaceName(type);
}

SensorBaseConfigMap baseConfig(const std::string& name, uint64_t bus,
                               uint64_t addr)
{
    return {{"Name", name},
            {"Bus", bus},
            {"Address", addr},
            {"PollRate", fastPoll}};
}

bool near(double a, double b)
{
    return std::fabs(a - b) < 1e-6;
}

// sd-bus only lets a message be read once it is sealed; sealing a locally
// built signal lets the handler parse it without a bus round trip.
void sealForReading(sdbusplus::message_t& msg)
{
    EXPECT_GE(sd_bus_message_seal(msg.get(), 1, 0), 0);
    EXPECT_GE(sd_bus_message_rewind(msg.get(), 1), 0);
}

// ---------------------------------------------------------------------------
// Pure helpers
// ---------------------------------------------------------------------------

class HwmonPureTest : public testing::Test
{
  protected:
    FakeSysfs fake;
};

// The daemon's main(), run in a forked child (see ForkMain.hpp) so its
// start-up code and signal/timer handlers are exercised.
TEST_F(HwmonPureTest, Main_RunsInChild_StartsAndStops)
{
    fork_main::run(test_bus::sharedIo(), hwmonTempMain,
                   std::chrono::milliseconds(6500), [] {
                       for (const auto& [type, dt] : sensorTypes)
                       {
                           fork_main::pokeConfig(type);
                       }
                   });
    SUCCEED();
}

TEST_F(HwmonPureTest, SensorParameters_Temperature_ScaledToDegrees)
{
    auto params = getSensorParameters("/sys/class/hwmon/hwmon0/temp1_input");

    EXPECT_EQ(params.typeName, "temperature");
    EXPECT_EQ(params.units, sensor_paths::unitDegreesC);
    EXPECT_DOUBLE_EQ(params.scaleValue, 0.001);
    EXPECT_DOUBLE_EQ(params.offsetValue, 0.0);
    EXPECT_DOUBLE_EQ(params.minValue, -128.0);
    EXPECT_DOUBLE_EQ(params.maxValue, 127.0);
}

TEST_F(HwmonPureTest, SensorParameters_PressureAndHumidity_UseOwnUnits)
{
    auto pressure = getSensorParameters(
        "/sys/bus/iio/devices/iio:device0/in_pressure_input");
    EXPECT_EQ(pressure.typeName, "pressure");
    EXPECT_EQ(pressure.units, sensor_paths::unitPascals);
    EXPECT_DOUBLE_EQ(pressure.scaleValue, 1000.0);

    auto humidity = getSensorParameters(
        "/sys/bus/iio/devices/iio:device0/in_humidityrelative_input");
    EXPECT_EQ(humidity.typeName, "humidity");
    EXPECT_EQ(humidity.units, sensor_paths::unitPercentRH);
    EXPECT_DOUBLE_EQ(humidity.scaleValue, 0.001);
}

TEST_F(HwmonPureTest, SensorParameters_RawChannel_ReadsOffsetAndScale)
{
    fake.writeFile("/sys/bus/iio/devices/iio:device0/in_temp_offset", "1000\n");
    fake.writeFile("/sys/bus/iio/devices/iio:device0/in_temp_scale", "2\n");
    auto withFiles =
        getSensorParameters("/sys/bus/iio/devices/iio:device0/in_temp_raw");
    EXPECT_DOUBLE_EQ(withFiles.offsetValue, 1000.0);
    EXPECT_DOUBLE_EQ(withFiles.scaleValue, 0.002);

    // Missing offset and scale files keep the defaults.
    auto without =
        getSensorParameters("/sys/bus/iio/devices/iio:device1/in_pressure_raw");
    EXPECT_DOUBLE_EQ(without.offsetValue, 0.0);
    EXPECT_DOUBLE_EQ(without.scaleValue, 1000.0);
}

TEST_F(HwmonPureTest, BuildSensorConfigMap_ValidInvalidAndDuplicateEntries)
{
    ManagedObjectType configs;
    auto base = baseConfig("TempA", 3, 0x48);
    base["Name1"] = std::string("TempB");
    base["Name2"] = std::string("TempC");
    configs[sdbusplus::message::object_path("/a/valid")][cfgIface("TMP75")] =
        base;
    // No Bus/Address: ignored silently.
    configs[sdbusplus::message::object_path("/b/nobus")][cfgIface("TMP75")] = {
        {"Name", std::string("X")}};
    // Wrong types: reported and ignored.
    configs[sdbusplus::message::object_path("/c/badtype")][cfgIface("TMP75")] =
        {{"Bus", std::string("3")}, {"Address", uint64_t{1}}};
    // Duplicate bus/address.
    configs[sdbusplus::message::object_path("/d/duplicate")]
           [cfgIface("TMP75")] = baseConfig("Other", 3, 0x48);
    // Valid location without any name.
    configs[sdbusplus::message::object_path("/e/noname")][cfgIface("TMP75")] = {
        {"Bus", uint64_t{4}}, {"Address", uint64_t{2}}};

    auto map = buildSensorConfigMap(configs);

    ASSERT_EQ(map.size(), 2U);
    const auto& entry = map.at({3, 0x48});
    EXPECT_EQ(entry.sensorPath, "/a/valid");
    EXPECT_EQ(entry.name,
              (std::vector<std::string>{"TempA", "TempB", "TempC"}));
    EXPECT_TRUE(map.at({4, 2}).name.empty());
}

TEST_F(HwmonPureTest, SensorNumberAndLun_PerChannelKeysOverrideBase)
{
    SensorBaseConfigMap cfg{{"SensorNumber", uint64_t{10}},
                            {"LUN", uint64_t{1}},
                            {"SensorNumber2", uint64_t{20}},
                            {"LUN2", uint64_t{2}}};

    EXPECT_EQ(getSensorNumberAndLun(cfg, std::nullopt),
              (std::pair<uint16_t, uint8_t>{10, 1}));
    EXPECT_EQ(getSensorNumberAndLun(cfg, 2),
              (std::pair<uint16_t, uint8_t>{20, 2}));
    // No per-channel keys for index 3: fall back to the base keys.
    EXPECT_EQ(getSensorNumberAndLun(cfg, 3),
              (std::pair<uint16_t, uint8_t>{10, 1}));
    EXPECT_EQ(getSensorNumberAndLun({}, 1),
              (std::pair<uint16_t, uint8_t>{defaultSensorNumber, defaultLun}));
}

// ---------------------------------------------------------------------------
// D-Bus backed tests
// ---------------------------------------------------------------------------

class HwmonTest : public testing::Test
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
    }

    void TearDown() override
    {
        if (!conn)
        {
            return;
        }
        sensors.clear();
        test_bus::runFor(io, 50ms);
        objects.reset();
        fake.reset();
    }

    void put(const std::string& path, const std::string& content)
    {
        fake->writeFile(path, content + "\n");
    }

    // /sys/class/hwmon/hwmon<idx> backed by i2c device <bus>-<addr>.
    std::string addHwmon(int idx, const std::string& bus,
                         const std::string& addr)
    {
        const std::string dir = "/sys/class/hwmon/hwmon" + std::to_string(idx);
        fake->makeDirs(dir);
        const std::string target =
            "/sys/devices/platform/ahb/i2c-" + bus + "/" + bus + "-" + addr;
        fake->makeDirs(target);
        fake->link(dir + "/device", target);
        return dir;
    }

    // /sys/bus/iio/devices/iio:device<idx> backed by i2c device <bus>-<addr>.
    std::string addIio(int idx, const std::string& bus, const std::string& addr)
    {
        const std::string real = "/sys/bus/i2c/devices/" + bus + "-" + addr +
                                 "/iio:device" + std::to_string(idx);
        fake->makeDirs(real);
        fake->link("/sys/bus/iio/devices/iio:device" + std::to_string(idx),
                   real);
        return "/sys/bus/iio/devices/iio:device" + std::to_string(idx);
    }

    void addTmp75(const std::string& objName, const SensorBaseConfigMap& props)
    {
        objects->add(configRoot + objName, cfgIface("TMP75"), props);
    }

    void scan(const std::shared_ptr<boost::container::flat_set<std::string>>&
                  changed = nullptr,
              bool activateOnly = false)
    {
        createSensors(io, *server, sensors, conn, changed, activateOnly);
    }

    bool waitValue(const std::string& name, double expected)
    {
        return test_bus::runUntil(io, [&] {
            auto it = sensors.find(name);
            return it != sensors.end() && it->second != nullptr &&
                   near(it->second->value, expected);
        });
    }

    bool waitSensor(const std::string& name)
    {
        return test_bus::runUntil(io, [&] {
            auto it = sensors.find(name);
            return it != sensors.end() && it->second != nullptr;
        });
    }

    size_t sensorCount() const
    {
        return static_cast<size_t>(
            std::count_if(sensors.begin(), sensors.end(),
                          [](const auto& e) { return e.second != nullptr; }));
    }

    void settle()
    {
        test_bus::runFor(io, 400ms);
    }

    std::shared_ptr<HwmonTempSensor> makeSensor(
        const std::string& path, const std::string& name, double offset = 0.0,
        double scale = 0.001, std::vector<Threshold>&& thresholds = {})
    {
        SensorParams params{
            -128.0,       127.0, offset, scale, sensor_paths::unitDegreesC,
            "temperature"};
        return std::make_shared<HwmonTempSensor>(
            path, "TMP75", *server, conn, io, name, std::move(thresholds),
            params, static_cast<float>(fastPoll),
            "/xyz/openbmc_project/inventory/system/board/Tmp",
            PowerState::always, nullptr, defaultSensorNumber, defaultLun);
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    std::unique_ptr<sdbusplus::asio::object_server> server;
    std::unique_ptr<fake_config::Objects> objects;
    std::unique_ptr<FakeSysfs> fake;
    boost::container::flat_map<std::string, std::shared_ptr<HwmonTempSensor>>
        sensors;
};

// ---------------------------------------------------------------------------
// HwmonTempSensor
// ---------------------------------------------------------------------------

TEST_F(HwmonTest, Sensor_Poll_AppliesOffsetAndScale)
{
    put("/sys/class/hwmon/hwmon0/temp1_input", "1000");
    auto sensor =
        makeSensor("/sys/class/hwmon/hwmon0/temp1_input", "Temp A", 2.0, 0.5);

    sensor->setupRead();

    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->value == 501.0; }));
    EXPECT_EQ(sensor->name, "Temp_A");
    EXPECT_TRUE(sensor->isActive());
}

TEST_F(HwmonTest, Sensor_GarbageContent_CountsErrorsUntilInError)
{
    put("/sys/class/hwmon/hwmon0/temp1_input", "n/a");
    auto sensor = makeSensor("/sys/class/hwmon/hwmon0/temp1_input", "Temp A");

    sensor->setupRead();

    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->inError(); }));
}

TEST_F(HwmonTest, Sensor_DeactivateAndActivate_SwitchesInputFile)
{
    put("/sys/class/hwmon/hwmon0/temp1_input", "10000");
    put("/sys/class/hwmon/hwmon1/temp1_input", "20000");
    auto sensor = makeSensor("/sys/class/hwmon/hwmon0/temp1_input", "Temp A");
    sensor->setupRead();
    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return near(sensor->value, 10.0); }));

    sensor->deactivate();
    EXPECT_FALSE(sensor->isActive());
    EXPECT_EQ(sensor->getI2CDevice(), nullptr);

    sensor->activate("/sys/class/hwmon/hwmon1/temp1_input", nullptr);
    // Activating an active sensor is a no-op.
    sensor->activate("/sys/class/hwmon/hwmon0/temp1_input", nullptr);
    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return near(sensor->value, 20.0); }));
}

TEST_F(HwmonTest, Sensor_ThresholdCrossed_ChecksThresholdsOnEveryReading)
{
    put("/sys/class/hwmon/hwmon0/temp1_input", "90000");
    auto sensor =
        makeSensor("/sys/class/hwmon/hwmon0/temp1_input", "Temp A", 0.0, 0.001,
                   {Threshold(Level::CRITICAL, Direction::HIGH, 80.0, 1.0)});

    sensor->setupRead();

    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return near(sensor->value, 90.0); }));
}

TEST_F(HwmonTest, Sensor_DestroyedWhileReadPending_NoCrash)
{
    put("/sys/class/hwmon/hwmon0/temp1_input", "1000");
    auto sensor = makeSensor("/sys/class/hwmon/hwmon0/temp1_input", "Temp A");
    sensor->setupRead();
    sensor.reset();
    test_bus::runFor(io, 100ms);
    SUCCEED();
}

// ---------------------------------------------------------------------------
// createSensors
// ---------------------------------------------------------------------------

TEST_F(HwmonTest, CreateSensors_NoDevices_Nothing)
{
    addTmp75("Tmp1", baseConfig("TempA", 3, 0x48));
    scan();
    settle();
    EXPECT_EQ(sensorCount(), 0U);
}

TEST_F(HwmonTest, CreateSensors_HwmonDevice_CreatesNamedChannels)
{
    const std::string dir = addHwmon(0, "3", "0048");
    put(dir + "/temp1_input", "30000");
    put(dir + "/temp2_input", "25000");
    auto base = baseConfig("TempA", 3, 0x48);
    base["Name1"] = std::string("TempB");
    base["SensorNumber"] = uint64_t{5};
    base["SensorNumber1"] = uint64_t{6};
    addTmp75("Tmp1", base);
    objects->add(configRoot + std::string("Tmp1"),
                 cfgIface("TMP75") + ".Thresholds0",
                 {{"Severity", 1.0},
                  {"Direction", std::string("greater than")},
                  {"Value", 100.0}});
    objects->add(configRoot + std::string("Tmp1"),
                 cfgIface("TMP75") + ".Thresholds1",
                 {{"Severity", 0.0},
                  {"Direction", std::string("greater than")},
                  {"Value", 90.0},
                  {"Index", uint64_t{2}}});

    scan();

    ASSERT_TRUE(waitValue("TempA", 30.0));
    ASSERT_TRUE(waitValue("TempB", 25.0));
    EXPECT_EQ(sensors["TempA"]->sensorNumber, 5);
    EXPECT_EQ(sensors["TempB"]->sensorNumber, 6);
}

TEST_F(HwmonTest, CreateSensors_IioDevices_ComputeRawPressureAndHumidity)
{
    const std::string dps = addIio(0, "3", "0050");
    put(dps + "/in_temp_raw", "20000");
    put(dps + "/in_temp_offset", "1000");
    put(dps + "/in_temp_scale", "2");
    put(dps + "/in_pressure_input", "101");
    const std::string hdc = addIio(1, "3", "0051");
    put(hdc + "/in_humidityrelative_input", "45000");

    auto dpsCfg = baseConfig("DpsTemp", 3, 0x50);
    dpsCfg["Name1"] = std::string("DpsPress");
    objects->add(configRoot + std::string("Dps"), cfgIface("DPS310"), dpsCfg);
    auto hdcCfg = baseConfig("HdcTemp", 3, 0x51);
    hdcCfg["Name1"] = std::string("Humid");
    objects->add(configRoot + std::string("Hdc"), cfgIface("HDC1080"), hdcCfg);

    scan();

    EXPECT_TRUE(waitValue("DpsTemp", 42.0));
    EXPECT_TRUE(waitValue("DpsPress", 101000.0));
    EXPECT_TRUE(waitValue("Humid", 45.0));
}

TEST_F(HwmonTest, CreateSensors_InvalidDevicesAndConfigs_Skipped)
{
    // No matching configuration for this bus/address.
    put(addHwmon(0, "8", "0011") + "/temp1_input", "1000");
    // Unusable device name.
    put(addHwmon(1, "99999999999999999999", "0012") + "/temp1_input", "1000");
    // Configuration without a Name.
    put(addHwmon(2, "3", "0013") + "/temp1_input", "1000");
    // hwmon directory without a device link.
    put("/sys/class/hwmon/hwmon3/temp1_input", "1000");
    objects->add(configRoot + std::string("NoName"), cfgIface("TMP75"),
                 {{"Bus", uint64_t{3}}, {"Address", uint64_t{0x13}}});

    scan();
    settle();

    EXPECT_EQ(sensorCount(), 0U);
}

TEST_F(HwmonTest, CreateSensors_LabelsPermitList_FiltersChannels)
{
    const std::string dir = addHwmon(0, "3", "0048");
    put(dir + "/temp1_input", "30000");
    put(dir + "/temp1_label", "Die");
    put(dir + "/temp2_input", "25000");
    put(dir + "/temp2_label", "Ambient");
    auto base = baseConfig("TempA", 3, 0x48);
    base["Name1"] = std::string("TempB");
    base["Labels"] = std::vector<std::string>{"Die"};
    addTmp75("Tmp1", base);

    scan();

    ASSERT_TRUE(waitValue("TempA", 30.0));
    settle();
    EXPECT_FALSE(sensors.contains("TempB") && sensors["TempB"] != nullptr);
}

TEST_F(HwmonTest, CreateSensors_TypedDevice_InstantiatesI2cDevice)
{
    const std::string dir = addHwmon(0, "3", "0048");
    put(dir + "/temp1_input", "30000");
    fake->makeDirs("/sys/bus/i2c/devices/i2c-3/3-0048/hwmon");
    auto base = baseConfig("TempA", 3, 0x48);
    base["Type"] = std::string("TMP75");
    addTmp75("Tmp1", base);

    scan();

    ASSERT_TRUE(waitValue("TempA", 30.0));
    EXPECT_NE(sensors["TempA"]->getI2CDevice(), nullptr);
}

TEST_F(HwmonTest, CreateSensors_RescanAndActivateOnly_UpdateExistingSensors)
{
    const std::string dir = addHwmon(0, "3", "0048");
    put(dir + "/temp1_input", "30000");
    addTmp75("Tmp1", baseConfig("TempA", 3, 0x48));
    scan();
    ASSERT_TRUE(waitSensor("TempA"));
    std::weak_ptr<HwmonTempSensor> first = sensors["TempA"];

    // Not signalled: untouched.
    auto changed = std::make_shared<boost::container::flat_set<std::string>>();
    changed->insert("/xyz/openbmc_project/sensors/temperature/Other");
    scan(changed);
    settle();
    EXPECT_FALSE(first.expired());

    // Signalled: recreated.
    changed->insert("/xyz/openbmc_project/sensors/temperature/TempA");
    scan(changed);
    ASSERT_TRUE(test_bus::runUntil(io, [&] {
        return first.expired() && sensors["TempA"] != nullptr;
    }));

    // Deactivated sensors are re-activated by an activate-only scan.
    for (auto& entry : sensors)
    {
        entry.second->deactivate();
    }
    scan(nullptr, true);
    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return sensors["TempA"]->isActive(); }));
}

TEST_F(HwmonTest, PowerStateChanged_OffDeactivatesMatchingSensors)
{
    const std::string dir = addHwmon(0, "3", "0048");
    put(dir + "/temp1_input", "30000");
    addTmp75("Tmp1", baseConfig("TempA", 3, 0x48));
    scan();
    ASSERT_TRUE(waitSensor("TempA"));

    powerStateChanged(PowerState::on, false, sensors, io, *server, conn);
    EXPECT_TRUE(sensors["TempA"]->isActive()); // reads "always"

    powerStateChanged(PowerState::always, false, sensors, io, *server, conn);
    EXPECT_FALSE(sensors["TempA"]->isActive());

    // Powering on rescans (no sensors are found for the stale mapper tree).
    powerStateChanged(PowerState::always, true, sensors, io, *server, conn);
    test_bus::runFor(io, 300ms);
}

TEST_F(HwmonTest, InterfaceRemoved_MatchingConfiguration_ErasesSensors)
{
    put("/sys/class/hwmon/hwmon0/temp1_input", "1000");
    sensors["A"] = makeSensor("/sys/class/hwmon/hwmon0/temp1_input", "A");
    sensors["B"] = makeSensor("/sys/class/hwmon/hwmon0/temp1_input", "B");
    sensors["Null"] = nullptr;
    // Both sensors share the configuration path; only the interface list
    // decides what is removed.
    const std::string cfgPath =
        "/xyz/openbmc_project/inventory/system/board/Tmp";

    {
        auto msg = conn->new_signal("/xyz/openbmc_project/inventory",
                                    "org.freedesktop.DBus.ObjectManager",
                                    "InterfacesRemoved");
        msg.append(sdbusplus::message::object_path(cfgPath),
                   std::vector<std::string>{"xyz.openbmc_project.Other"});
        sealForReading(msg);
        interfaceRemoved(msg, sensors);
    }
    EXPECT_EQ(sensors.size(), 3U);

    {
        auto msg = conn->new_signal("/xyz/openbmc_project/inventory",
                                    "org.freedesktop.DBus.ObjectManager",
                                    "InterfacesRemoved");
        msg.append(sdbusplus::message::object_path(cfgPath),
                   std::vector<std::string>{cfgIface("TMP75")});
        sealForReading(msg);
        interfaceRemoved(msg, sensors);
    }
    EXPECT_EQ(sensors.size(), 1U); // only the null entry remains
}

// ---------------------------------------------------------------------------
// Must run last: PowerState::on creates the file-static power matches in
// Utils.cpp (bound to the shared connection for the rest of the process).
// ---------------------------------------------------------------------------

class HwmonPowerGateTest : public HwmonTest
{};

TEST_F(HwmonPowerGateTest, HostOff_ReadingsSuppressed)
{
    const std::string dir = addHwmon(0, "3", "0048");
    put(dir + "/temp1_input", "30000");
    setupPowerMatch(conn);
    auto base = baseConfig("TempA", 3, 0x48);
    base["PowerState"] = std::string("On");
    addTmp75("Tmp1", base);

    scan();

    // No host-state service exists: the reading is suppressed.
    ASSERT_TRUE(waitSensor("TempA"));
    settle();
    EXPECT_TRUE(std::isnan(sensors["TempA"]->value));
    EXPECT_FALSE(sensors["TempA"]->readingStateGood());
}

} // namespace
