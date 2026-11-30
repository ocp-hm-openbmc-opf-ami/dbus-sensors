#include "ForkMain.hpp"
#include "PSUEvent.hpp"
#include "PSUSensor.hpp"
#include "PwmSensor.hpp"
#include "SensorPaths.hpp"
#include "SysfsRedirect.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"
#include "VariantVisitors.hpp"

#include <boost/algorithm/string/case_conv.hpp>
#include <boost/algorithm/string/replace.hpp>
#include <boost/asio/executor_work_guard.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/container/flat_map.hpp>
#include <boost/container/flat_set.hpp>
#include <gpiod.hpp>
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
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <regex>
#include <string>
#include <thread>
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
#define main psuSensorMain
#include "../psu/PSUSensorMain.cpp"
#undef main
#pragma GCC diagnostic pop

namespace
{

using namespace std::chrono_literals;
using sysfs_redirect::FakeSysfs;

constexpr const char* hwmonRoot = "/sys/class/hwmon";
constexpr const char* configRoot = "/xyz/openbmc_project/inventory/system/";
constexpr double fastPoll = 0.02;

std::string cfgIface(const std::string& type)
{
    return configInterfaceName(type);
}

SensorBaseConfigMap baseConfig(const std::string& name, uint64_t bus,
                               uint64_t addr, bool withType = false)
{
    SensorBaseConfigMap base{{"Name", name},
                             {"Bus", bus},
                             {"Address", addr},
                             {"PollRate", fastPoll}};
    if (withType)
    {
        base["Type"] = std::string("pmbus");
    }
    return base;
}

void addConfig(ManagedObjectType& configs, const std::string& objName,
               const SensorBaseConfigMap& base,
               const std::string& type = "pmbus")
{
    configs[sdbusplus::message::object_path(configRoot + objName)]
           [cfgIface(type)] = base;
}

// Creates /sys/class/hwmon/hwmon<index> with a driver name and a "device"
// link that resolves to .../i2c-<bus>/<bus>-<addr>.
std::string addHwmon(FakeSysfs& fake, int index, const std::string& driver,
                     const std::string& bus, unsigned int addr)
{
    const std::string dir =
        std::string(hwmonRoot) + "/hwmon" + std::to_string(index);
    fake.writeFile(dir + "/name", driver + "\n");
    std::array<char, 16> addrText{};
    std::snprintf(addrText.data(), addrText.size(), "%04x", addr);
    const std::string target = "/sys/devices/platform/ahb/i2c-" + bus + "/" +
                               bus + "-" + addrText.data();
    fake.makeDirs(target);
    fake.link(dir + "/device", target);
    return dir;
}

class PSUMainTest : public testing::Test
{
  protected:
    void SetUp() override
    {
        conn = test_bus::sharedConnection();
        if (!conn)
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        server = std::make_unique<sdbusplus::asio::object_server>(conn, true);
        propertyInitialize();
        resetState();
        fake = std::make_unique<FakeSysfs>();
    }

    void TearDown() override
    {
        if (!conn)
        {
            return;
        }
        resetState();
        test_bus::runFor(io, 50ms);
        fake.reset();
    }

    static void resetState()
    {
        sensors.clear();
        combineEvents.clear();
        pwmSensors.clear();
        cpuPresence.clear();
    }

    void scan(const ManagedObjectType& configs,
              const std::shared_ptr<boost::container::flat_set<std::string>>&
                  changed = nullptr,
              bool activateOnly = false)
    {
        createSensorsCallback(io, *server, conn, configs, changed,
                              activateOnly);
    }

    bool waitValue(const std::string& name, double expected)
    {
        return test_bus::runUntil(io, [&] {
            auto it = sensors.find(name);
            return it != sensors.end() && it->second != nullptr &&
                   it->second->value == expected;
        });
    }

    bool hasSensor(const std::string& name) const
    {
        auto it = sensors.find(name);
        return it != sensors.end() && it->second != nullptr;
    }

    size_t sensorCount() const
    {
        return static_cast<size_t>(
            std::count_if(sensors.begin(), sensors.end(),
                          [](const auto& e) { return e.second != nullptr; }));
    }

    void put(const std::string& path, const std::string& content)
    {
        fake->writeFile(path, content + "\n");
    }

    // A complete pmbus device on bus 3, address 0x58.
    std::string populatePmbus()
    {
        const std::string d = addHwmon(*fake, 3, "pmbus", "3", 0x58);
        put(d + "/in1_input", "12000");
        put(d + "/in1_label", "vin");
        put(d + "/in1_max", "15000");
        put(d + "/temp1_input", "30000");
        put(d + "/power1_input", "100000000");
        put(d + "/power1_label", "pin");
        put(d + "/fan1_input", "3000");
        put(d + "/pwm1", "50000");
        put(d + "/power1_alarm", "0");
        put(d + "/in1_beep", "0");
        put(d + "/in1_max_alarm", "0");
        put(d + "/in1_crit_alarm", "0");
        put(d + "/fan1_fault", "0");
        put(d + "/fan1_alarm", "0");
        return d;
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    std::unique_ptr<sdbusplus::asio::object_server> server;
    std::unique_ptr<FakeSysfs> fake;
};

// ---------------------------------------------------------------------------
// Event discovery helpers (plain files, no D-Bus)
// ---------------------------------------------------------------------------

class PSUEventScanTest : public testing::Test
{
  protected:
    PSUEventScanTest()
    {
        auto tmpl = std::to_array("/tmp/psuEventScanXXXXXX");
        dir = mkdtemp(tmpl.data());
    }

    ~PSUEventScanTest() override
    {
        std::filesystem::remove_all(dir);
    }

    PSUEventScanTest(const PSUEventScanTest&) = delete;
    PSUEventScanTest(PSUEventScanTest&&) = delete;
    PSUEventScanTest& operator=(const PSUEventScanTest&) = delete;
    PSUEventScanTest& operator=(PSUEventScanTest&&) = delete;

    void touch(const std::string& name)
    {
        std::ofstream(dir / name) << "0\n";
    }

    std::filesystem::path dir;
};

TEST_F(PSUEventScanTest, CheckEvent_ExistingAttributes_Collected)
{
    touch("power1_alarm");
    touch("in1_beep");
    EventPathList match{{"PredictiveFailure", {"power1_alarm", "missing"}},
                        {"ACLost", {"in1_beep"}},
                        {"Failure", {"in2_alarm"}}};
    EventPathList found;

    checkEvent(dir.string(), match, found);

    ASSERT_EQ(found.size(), 2U);
    EXPECT_EQ(found["PredictiveFailure"],
              (std::vector<std::string>{(dir / "power1_alarm").string()}));
    EXPECT_EQ(found["ACLost"],
              (std::vector<std::string>{(dir / "in1_beep").string()}));
}

TEST_F(PSUEventScanTest, CheckGroupEvent_FanAttributes_GroupedByFan)
{
    touch("fan1_fault");
    touch("fan1_alarm");
    touch("fan2_fault");
    touch("fan3_input");
    GroupEventPathList groups;

    checkGroupEvent(dir.string(), groups);

    ASSERT_TRUE(groups.contains("FanFault"));
    EXPECT_EQ(groups["FanFault"]["fan1"].size(), 2U);
    EXPECT_EQ(groups["FanFault"]["fan2"].size(), 1U);
    EXPECT_FALSE(groups["FanFault"].contains("fan3"));
}

TEST_F(PSUEventScanTest, CheckGroupEvent_MissingDirectory_NoGroups)
{
    GroupEventPathList groups;
    checkGroupEvent((dir / "absent").string(), groups);
    EXPECT_TRUE(groups.empty());
}

TEST_F(PSUEventScanTest, CheckEventLimits_InputAttribute_FindsAlarmFiles)
{
    touch("in1_max_alarm");
    touch("in1_crit_alarm");
    touch("in1_lcrit_alarm");
    const EventPathList limits{
        {"PredictiveFailure", {"max_alarm", "min_alarm"}},
        {"Failure", {"crit_alarm", "lcrit_alarm"}}};
    EventPathList found;

    checkEventLimits((dir / "in1_input").string(), limits, found);

    ASSERT_EQ(found["PredictiveFailure"].size(), 1U);
    ASSERT_EQ(found["Failure"].size(), 2U);
}

TEST_F(PSUEventScanTest, CheckEventLimits_NotAnInputAttribute_Skipped)
{
    touch("in1_max_alarm");
    const EventPathList limits{{"PredictiveFailure", {"max_alarm"}}};
    EventPathList found;

    checkEventLimits((dir / "in1_label").string(), limits, found);
    checkEventLimits("nounderscore", limits, found);

    EXPECT_TRUE(found.empty());
}

// ---------------------------------------------------------------------------
// PWM sensors
// ---------------------------------------------------------------------------

// The daemon's main(), run in a forked child (see ForkMain.hpp) so its
// start-up code and signal/timer handlers are exercised.
TEST_F(PSUMainTest, Main_RunsInChild_StartsAndStops)
{
    fork_main::run(test_bus::sharedIo(), psuSensorMain,
                   std::chrono::milliseconds(6500), [] {
                       for (const auto& [type, dt] : sensorTypes)
                       {
                           fork_main::pokeConfig(type);
                       }
                       fork_main::pokeCpuPresence();
                   });
    SUCCEED();
}

TEST_F(PSUMainTest, CheckPwmSensor_FanWithPwmFile_CreatedOnce)
{
    const std::string dir = addHwmon(*fake, 1, "pmbus", "3", 0x58);
    put(dir + "/fan1_input", "1000");
    put(dir + "/fan2_input", "1000");
    put(dir + "/temp1_input", "1000");
    put(dir + "/pwm1", "100000");
    std::string fanHead = "fan1";
    std::string fan2Head = "fan2";
    std::string tempHead = "temp1";
    const std::string objPath = "/xyz/openbmc_project/inventory/psu";

    checkPWMSensor(dir + "/fan1_input", fanHead, objPath, conn, *server, "PSU1",
                   5, 1);
    EXPECT_EQ(pwmSensors.size(), 1U);
    // A second call for the same fan is ignored.
    checkPWMSensor(dir + "/fan1_input", fanHead, objPath, conn, *server, "PSU1",
                   5, 1);
    EXPECT_EQ(pwmSensors.size(), 1U);
    // No pwm2 file, and a non-fan label.
    checkPWMSensor(dir + "/fan2_input", fan2Head, objPath, conn, *server,
                   "PSU1", 5, 1);
    checkPWMSensor(dir + "/temp1_input", tempHead, objPath, conn, *server,
                   "PSU1", 5, 1);
    EXPECT_EQ(pwmSensors.size(), 1U);
    EXPECT_TRUE(pwmSensors.contains("PSU1fan1"));
}

// ---------------------------------------------------------------------------
// createSensorsCallback: hwmon devices
// ---------------------------------------------------------------------------

TEST_F(PSUMainTest, CreateSensors_NoHwmonDevices_Nothing)
{
    ManagedObjectType configs;
    addConfig(configs, "psu", baseConfig("PSU1", 3, 0x58));
    scan(configs);
    EXPECT_EQ(sensorCount(), 0U);
    EXPECT_TRUE(combineEvents.empty());
}

TEST_F(PSUMainTest, CreateSensors_FullPmbusDevice_PublishesSensorsAndEvents)
{
    populatePmbus();
    ManagedObjectType configs;
    auto base = baseConfig("PSU1", 3, 0x58);
    base["PowerScaleFactor"] = int64_t{1000000};
    addConfig(configs, "psu", base);
    configs.begin()->second[cfgIface("pmbus") + ".Thresholds0"] = {
        {"Severity", 0.0},
        {"Direction", std::string("greater than")},
        {"Value", 80.0},
        {"Label", std::string("temp1")}};

    scan(configs);

    EXPECT_EQ(sensorCount(), 5U);
    EXPECT_TRUE(waitValue("PSU1 Input Voltage", 12.0));
    EXPECT_TRUE(waitValue("PSU1 Max Input Voltage", 15.0));
    EXPECT_TRUE(waitValue("PSU1 Temperature", 30.0));
    EXPECT_TRUE(waitValue("PSU1 Input Power", 100.0));
    EXPECT_TRUE(waitValue("PSU1 Fan Speed 1", 3000.0));
    EXPECT_TRUE(pwmSensors.contains("PSU1fan1"));
    ASSERT_TRUE(combineEvents.contains("PSU1OperationalStatus"));
    EXPECT_NE(combineEvents["PSU1OperationalStatus"], nullptr);
}

TEST_F(PSUMainTest, CreateSensors_TypedDevice_InstantiatesI2cDevice)
{
    populatePmbus();
    // Present, non-static i2c device: the stale instance is recreated.
    fake->makeDirs("/sys/bus/i2c/devices/i2c-3/3-0058/hwmon");
    ManagedObjectType configs;
    addConfig(configs, "psu", baseConfig("PSU1", 3, 0x58, true));

    scan(configs);
    ASSERT_TRUE(hasSensor("PSU1 Temperature"));
    EXPECT_NE(sensors["PSU1 Temperature"]->getI2CDevice(), nullptr);

    // On a rescan with activateOnly, an active sensor keeps its device.
    scan(configs, nullptr, true);
    EXPECT_TRUE(sensors["PSU1 Temperature"]->isActive());
}

TEST_F(PSUMainTest, CreateSensors_ActivateOnly_ReactivatesDeactivatedSensors)
{
    populatePmbus();
    ManagedObjectType configs;
    addConfig(configs, "psu", baseConfig("PSU1", 3, 0x58));
    scan(configs);
    for (auto& entry : sensors)
    {
        ASSERT_NE(entry.second, nullptr);
        entry.second->deactivate();
        EXPECT_FALSE(entry.second->isActive());
    }

    scan(configs, nullptr, true);

    for (auto& entry : sensors)
    {
        ASSERT_NE(entry.second, nullptr);
        EXPECT_TRUE(entry.second->isActive());
    }
}

TEST_F(PSUMainTest, CreateSensors_Rescan_OnlyChangedDevicesUpdated)
{
    populatePmbus();
    const std::string d2 = addHwmon(*fake, 4, "pmbus", "4", 0x59);
    put(d2 + "/temp1_input", "20000");
    ManagedObjectType configs;
    addConfig(configs, "psu1", baseConfig("PSU1", 3, 0x58));
    addConfig(configs, "psu2", baseConfig("PSU2", 4, 0x59));

    // Only PSU2 was signalled as changed.
    auto changed = std::make_shared<boost::container::flat_set<std::string>>();
    changed->insert(std::string(configRoot) + "psu2/PSU2");
    changed->insert(std::string(configRoot) + "other");
    scan(configs, changed);

    EXPECT_TRUE(hasSensor("PSU2 Temperature"));
    EXPECT_FALSE(hasSensor("PSU1 Temperature"));
    EXPECT_EQ(changed->size(), 1U); // the matched entry was consumed
}

TEST_F(PSUMainTest, CreateSensors_CpuRequired_SkippedUntilCpuPresent)
{
    populatePmbus();
    ManagedObjectType configs;
    auto base = baseConfig("PSU1", 3, 0x58);
    base["CPURequired"] = uint64_t{1};
    addConfig(configs, "psu", base);

    scan(configs);
    EXPECT_EQ(sensorCount(), 0U);

    cpuPresence[1] = false;
    scan(configs);
    EXPECT_EQ(sensorCount(), 0U);

    cpuPresence[1] = true;
    scan(configs);
    EXPECT_TRUE(hasSensor("PSU1 Temperature"));
}

TEST_F(PSUMainTest, CreateSensors_InvalidDeviceAndConfigs_AllSkipped)
{
    const std::string unknown = addHwmon(*fake, 1, "unknowndrv", "3", 0x10);
    put(unknown + "/temp1_input", "1000");
    const std::string badPath = std::string(hwmonRoot) + "/hwmon2";
    fake->writeFile(badPath + "/name", "pmbus\n");
    fake->writeFile(badPath + "/temp1_input", "1000\n");
    fake->makeDirs("/sys/devices/platform/foo/bar");
    fake->link(badPath + "/device", "/sys/devices/platform/foo/bar");
    const std::string hugeBus =
        addHwmon(*fake, 3, "pmbus", "99999999999999999999", 0x13);
    put(hugeBus + "/temp1_input", "1000");
    struct Case
    {
        int index;
        std::string bus;
        unsigned int addr;
        std::string objName;
    };
    const std::array<Case, 6> cases{
        {{4, "5", 0x20, "nomatch"},
         {5, "6", 0x21, "noname"},
         {6, "7", 0x22, "badname"},
         {7, "8", 0x23, "noaddr"},
         {8, "9", 0x24, "stringbus"},
         {9, "10", 0x25, "badaddr"}}};
    for (const auto& c : cases)
    {
        const std::string d = addHwmon(*fake, c.index, "pmbus", c.bus, c.addr);
        put(d + "/temp1_input", "1000");
    }

    ManagedObjectType configs;
    // An object without any supported configuration interface.
    configs[sdbusplus::message::object_path(std::string(configRoot) + "a_none")]
           ["xyz.openbmc_project.Configuration.Unrelated"] = {};
    addConfig(configs, "nomatch", baseConfig("X", 99, 0x20));
    auto noName = baseConfig("X", 6, 0x21);
    noName.erase("Name");
    addConfig(configs, "noname", noName);
    auto badName = baseConfig("X", 7, 0x22);
    badName["Name"] = uint64_t{5};
    addConfig(configs, "badname", badName);
    auto noAddr = baseConfig("X", 8, 0x23);
    noAddr.erase("Address");
    addConfig(configs, "noaddr", noAddr);
    auto stringBus = baseConfig("X", 9, 0x24);
    stringBus["Bus"] = std::string("9");
    addConfig(configs, "stringbus", stringBus);
    auto badAddr = baseConfig("X", 10, 0x25);
    badAddr["Address"] = std::string("0x25");
    addConfig(configs, "badaddr", badAddr);

    scan(configs);

    EXPECT_EQ(sensorCount(), 0U);
    EXPECT_TRUE(combineEvents.empty());
}

TEST_F(PSUMainTest, CreateSensors_UnrecognisedFilesAndLabels_Skipped)
{
    const std::string d = addHwmon(*fake, 3, "pmbus", "3", 0x58);
    put(d + "/_1_input", "1000");   // no alpha prefix
    put(d + "/foo1_input", "1000"); // not in the label table
    put(d + "/iin1_input", "1000"); // known label, unknown sensor type
    put(d + "/temp1_input", "1000");
    put(d + "/temp2_input", "1000");
    ManagedObjectType configs;
    auto base = baseConfig("PSU1", 3, 0x58);
    base["Labels"] = std::vector<std::string>{"temp1", "iin1", "foo1", "_1"};
    addConfig(configs, "psu", base);

    scan(configs);

    // temp2 is not in the Labels list; everything else is not creatable.
    EXPECT_EQ(sensorCount(), 1U);
    EXPECT_TRUE(hasSensor("PSU1 Temperature"));
}

TEST_F(PSUMainTest, CreateSensors_PerLabelCustomisations_AppliedOrRejected)
{
    const std::string d = addHwmon(*fake, 3, "pmbus", "3", 0x58);
    for (int i = 1; i <= 10; ++i)
    {
        put(d + "/temp" + std::to_string(i) + "_input", "3000");
    }
    ManagedObjectType configs;
    auto base = baseConfig("PSU1", 3, 0x58);
    base["temp1_Name"] = std::string("Custom Inlet");
    base["temp1_Scale"] = uint64_t{100};
    base["temp1_Min"] = -10.0;
    base["temp1_Max"] = 200.0;
    base["temp1_Offset"] = 1.5;
    base["temp1_PowerState"] = std::string("Always");
    base["temp1_SensorNumber"] = uint64_t{7};
    base["temp1_LUN"] = uint64_t{2};
    base["temp2_Name"] = std::vector<std::string>{"bad"};
    base["temp3_Scale"] = std::string("bad");
    base["temp4_Scale"] = uint64_t{0};
    base["temp5_Min"] = std::vector<std::string>{"bad"};
    base["temp6_Max"] = std::vector<std::string>{"bad"};
    base["temp7_Offset"] = std::vector<std::string>{"bad"};
    base["temp8_Name"] = std::string("");
    base["temp9_Min"] = 500.0;
    addConfig(configs, "psu", base);

    scan(configs);

    // temp10 cannot be paired with a Name field; the rest are rejected.
    EXPECT_EQ(sensorCount(), 1U);
    ASSERT_TRUE(hasSensor("Custom Inlet"));
    EXPECT_TRUE(waitValue("Custom Inlet", 31.5));
    EXPECT_EQ(sensors["Custom Inlet"]->sensorNumber, 7);
    EXPECT_EQ(sensors["Custom Inlet"]->lun, 2);
}

TEST_F(PSUMainTest, CreateSensors_SensorNumberAndLunVariants_Accepted)
{
    const std::string d = addHwmon(*fake, 3, "pmbus", "3", 0x58);
    put(d + "/temp1_input", "3000");
    ManagedObjectType invalidLabelKeys;
    auto base = baseConfig("PSU1", 3, 0x58);
    base["temp1_SensorNumber"] = std::vector<std::string>{"bad"};
    base["temp1_LUN"] = std::vector<std::string>{"bad"};
    addConfig(invalidLabelKeys, "psu", base);
    scan(invalidLabelKeys);
    ASSERT_TRUE(hasSensor("PSU1 Temperature"));
    EXPECT_EQ(sensors["PSU1 Temperature"]->sensorNumber, defaultSensorNumber);
    resetState();

    ManagedObjectType invalidBaseKeys;
    auto invalid = baseConfig("PSU1", 3, 0x58);
    invalid["SensorNumber"] = std::vector<std::string>{"bad"};
    invalid["LUN"] = std::vector<std::string>{"bad"};
    addConfig(invalidBaseKeys, "psu", invalid);
    scan(invalidBaseKeys);
    EXPECT_TRUE(hasSensor("PSU1 Temperature"));
    resetState();

    ManagedObjectType validBaseKeys;
    auto valid = baseConfig("PSU1", 3, 0x58);
    valid["SensorNumber"] = uint64_t{9};
    valid["LUN"] = uint64_t{1};
    addConfig(validBaseKeys, "psu", valid);
    scan(validBaseKeys);
    ASSERT_TRUE(hasSensor("PSU1 Temperature"));
    EXPECT_EQ(sensors["PSU1 Temperature"]->sensorNumber, 9);
    EXPECT_EQ(sensors["PSU1 Temperature"]->lun, 1);
}

TEST_F(PSUMainTest, CreateSensors_PwmNumberVariants_ValidatedPerFan)
{
    const std::string d = addHwmon(*fake, 3, "pmbus", "3", 0x58);
    for (int i = 1; i <= 4; ++i)
    {
        put(d + "/fan" + std::to_string(i) + "_input", "1000");
        put(d + "/pwm" + std::to_string(i), "50000");
    }
    ManagedObjectType configs;
    auto base = baseConfig("PSU1", 3, 0x58);
    base["fan1_PwmSensorNumber"] = uint64_t{70000}; // out of range
    base["fan1_PwmLUN"] = uint64_t{300};            // out of range
    base["fan2_PwmSensorNumber"] = std::vector<std::string>{"bad"};
    base["fan2_PwmLUN"] = std::vector<std::string>{"bad"};
    base["fan3_PwmSensorNumber"] = uint64_t{12};
    base["fan3_PwmLUN"] = uint64_t{3};
    addConfig(configs, "psu", base);

    scan(configs);

    EXPECT_EQ(pwmSensors.size(), 4U);
}

TEST_F(PSUMainTest, CreateSensors_ScaleFactorConfig_OverridesDefault)
{
    const std::string d = addHwmon(*fake, 3, "pmbus", "3", 0x58);
    put(d + "/temp1_input", "30000");
    ManagedObjectType configs;
    auto base = baseConfig("PSU1", 3, 0x58);
    base["TempScaleFactor"] = int64_t{10000};
    addConfig(configs, "psu", base);

    scan(configs);

    EXPECT_TRUE(waitValue("PSU1 Temperature", 3.0));
}

TEST_F(PSUMainTest, CreateSensors_IioDevice_ReadsRawChannels)
{
    fake->writeFile("/sys/bus/i2c/devices/3-0048/iio:device0/name",
                    "ADS1015\n");
    put("/sys/bus/i2c/devices/3-0048/iio:device0/in_voltage0_raw", "1500");
    put("/sys/bus/i2c/devices/3-0048/iio:device0/in_voltage1_raw", "2500");
    fake->link("/sys/bus/iio/devices/iio:device0",
               "/sys/bus/i2c/devices/3-0048/iio:device0");
    ManagedObjectType configs;
    addConfig(configs, "adc", baseConfig("PSU1", 3, 0x48), "ADS1015");
    auto& obj = configs.begin()->second;
    const std::string gpio = cfgIface("ADS1015") + ".BridgeGpio";
    obj[gpio + "0NoLabel"] = {{"Name", std::string("g0")}};
    obj[gpio + "1Other"] = {{"Label", std::string("in_voltage9")},
                            {"Name", std::string("g1")}};
    obj[gpio + "2NoName"] = {{"Label", std::string("in_voltage1")}};
    obj[gpio + "3Good"] = {{"Label", std::string("in_voltage1")},
                           {"Name", std::string("no_such_gpio")},
                           {"Polarity", std::string("Low")},
                           {"SetupTime", 0.01}};

    scan(configs);

    EXPECT_TRUE(hasSensor("PSU1 Output Voltage"));
    // IIO devices have no combined events.
    EXPECT_TRUE(combineEvents.empty());
    // Both channels map to the same sensor name; directory order decides
    // which one is published last.
    EXPECT_TRUE(test_bus::runUntil(io, [&] {
        const double v = sensors["PSU1 Output Voltage"]->value;
        return v == 1.5 || v == 2.5;
    }));
}

// ---------------------------------------------------------------------------
// Power state callbacks and CPU presence
// ---------------------------------------------------------------------------

TEST_F(PSUMainTest, PowerStateChanged_OffDeactivatesMatchingSensorsOnly)
{
    populatePmbus();
    ManagedObjectType configs;
    addConfig(configs, "psu", baseConfig("PSU1", 3, 0x58));
    scan(configs);
    ASSERT_GT(sensorCount(), 0U);

    powerStateChanged(PowerState::on, false, sensors, io, *server, conn);
    for (const auto& entry : sensors)
    {
        EXPECT_TRUE(entry.second->isActive());
    }

    sensors["PSU1 Temperature"] = nullptr; // tolerated by the loop
    powerStateChanged(PowerState::always, false, sensors, io, *server, conn);
    for (const auto& entry : sensors)
    {
        if (entry.second != nullptr)
        {
            EXPECT_FALSE(entry.second->isActive());
        }
    }
}

TEST_F(PSUMainTest, PowerStateChanged_On_RescansThroughMapper)
{
    populatePmbus();
    // No ObjectMapper or EntityManager exist: the async lookup fails and the
    // callback runs with an empty configuration.
    powerStateChanged(PowerState::on, true, sensors, io, *server, conn);
    createSensors(io, *server, conn, nullptr, false);
    test_bus::runFor(io, 300ms);
    EXPECT_EQ(sensorCount(), 0U);
}

TEST_F(PSUMainTest, GetPresentCpus_NoMapper_ErrorLogged)
{
    getPresentCpus(conn);
    EXPECT_TRUE(cpuPresence.empty());
}

TEST_F(PSUMainTest, GetPresentCpus_FakeInventory_RecordsPresentCpus)
{
    const std::string cpuBase = cpuInventoryPath;
    std::promise<bool> ready;
    auto readyFuture = ready.get_future();
    boost::asio::io_context fakeIo;
    std::thread fakeThread([&] {
        auto fakeConn = test_bus::connect(fakeIo);
        if (!fakeConn)
        {
            ready.set_value(false);
            return;
        }
        test_bus::requestName(*fakeConn, mapper::busName);
        test_bus::requestName(*fakeConn, "org.example.CpuInventory");
        sdbusplus::asio::object_server fakeServer(fakeConn, true);
        auto mapperIface =
            fakeServer.add_interface(mapper::path, mapper::interface);
        mapperIface->register_method(
            mapper::subtree,
            [cpuBase](const std::string&, int32_t,
                      const std::vector<std::string>&) -> GetSubTreeType {
                const std::string owner = "org.example.CpuInventory";
                const std::vector<std::string> ifaces{
                    "xyz.openbmc_project.Inventory.Item"};
                return {{cpuBase + "/cpu0", {{owner, ifaces}}},
                        {cpuBase + "/cpu1", {}},
                        {cpuBase + "/cpu2", {{owner, ifaces}}},
                        {cpuBase + "/cpuA", {{owner, ifaces}}},
                        {cpuBase + "/cpu3", {{owner, ifaces}}},
                        {cpuBase + "/dimm0", {{owner, ifaces}}}};
            });
        mapperIface->initialize();
        std::vector<std::shared_ptr<sdbusplus::asio::dbus_interface>> items;
        for (const auto& [name, present] :
             std::vector<std::pair<std::string, bool>>{
                 {"cpu0", true}, {"cpu2", false}, {"cpuA", true}})
        {
            auto item = fakeServer.add_interface(
                cpuBase + "/" + name, "xyz.openbmc_project.Inventory.Item");
            item->register_property("Present", present);
            item->initialize();
            items.push_back(item);
        }
        ready.set_value(true);
        auto guard = boost::asio::make_work_guard(fakeIo);
        fakeIo.run();
    });

    if (readyFuture.get())
    {
        getPresentCpus(conn);
        EXPECT_TRUE(cpuPresence.contains(0));
        EXPECT_TRUE(cpuPresence[0]);
        EXPECT_FALSE(cpuPresence.contains(1));
        EXPECT_FALSE(cpuPresence.contains(2));
        EXPECT_FALSE(cpuPresence.contains(3));
    }
    fakeIo.stop();
    fakeThread.join();
}

// ---------------------------------------------------------------------------
// Must run last: PowerState::on creates the file-static power matches in
// Utils.cpp (bound to the shared connection for the rest of the process).
// ---------------------------------------------------------------------------

class PSUMainPowerGateTest : public PSUMainTest
{};

TEST_F(PSUMainPowerGateTest, HostOff_SensorsAndEventsSuppressed)
{
    populatePmbus();
    setupPowerMatch(conn);
    ManagedObjectType configs;
    auto base = baseConfig("PSU1", 3, 0x58);
    base["PowerState"] = std::string("On");
    addConfig(configs, "psu", base);

    scan(configs);

    // No host-state service exists: readings are suppressed.
    test_bus::runFor(io, 300ms);
    ASSERT_TRUE(hasSensor("PSU1 Temperature"));
    EXPECT_TRUE(std::isnan(sensors["PSU1 Temperature"]->value));

    powerStateChanged(PowerState::on, false, sensors, io, *server, conn);
    EXPECT_FALSE(sensors["PSU1 Temperature"]->isActive());
}

} // namespace
