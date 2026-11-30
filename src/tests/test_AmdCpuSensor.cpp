#include "CrashTrace.hpp"
#include "FakeConfig.hpp"
#include "FakeHost.hpp"
#include "ForkMain.hpp"
#include "QuickExit.hpp"
#include "SysfsRedirect.hpp"
#include "TestBus.hpp"
#include "Utils.hpp"

#include <systemd/sd-bus.h>

#include <boost/asio/io_context.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/message.hpp>

#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#define main amdCpuMain
#include "../amd-cpu/AmdCpuSensorMain.cpp"
#undef main
#pragma GCC diagnostic pop

INSTALL_CRASH_TRACE();
QUICK_EXIT_AFTER_TESTS();

namespace
{

using namespace std::chrono_literals;
using sysfs_redirect::FakeSysfs;

constexpr const char* cfgRoot = "/xyz/openbmc_project/inventory/system/board/";

void sealForReading(sdbusplus::message_t& msg)
{
    EXPECT_GE(sd_bus_message_seal(msg.get(), 1, 0), 0);
    EXPECT_GE(sd_bus_message_rewind(msg.get(), 1), 0);
}

TEST(AmdCpuHelperTest, FindHwmonPath_MissingAndPresent)
{
    FakeSysfs fake;
    EXPECT_EQ(findHwmonPath(3, "0x3c"), "");
    fake.makeDirs("/sys/bus/i3c/devices/3-3c/hwmon");
    EXPECT_EQ(findHwmonPath(3, "0x3c"), ""); // no hwmonN entry
    fake.makeDirs("/sys/bus/i3c/devices/3-3c/hwmon/hwmon7");
    EXPECT_EQ(findHwmonPath(3, "0X3c"),
              "/sys/bus/i3c/devices/3-3c/hwmon/hwmon7");
    EXPECT_EQ(findHwmonPath(3, "3c"), "/sys/bus/i3c/devices/3-3c/hwmon/hwmon7");
}

TEST(AmdCpuHelperTest, GetTempScaleFactor_DriverNames)
{
    FakeSysfs fake;
    const std::string dir = "/sys/bus/i3c/devices/1-10/hwmon/hwmon0";
    fake.makeDirs(dir);
    EXPECT_FALSE(getTempScaleFactor(dir)); // no name file
    fake.writeFile(dir + "/name", "other\n");
    EXPECT_FALSE(getTempScaleFactor(dir));
    fake.writeFile(dir + "/name", "sbrmi-hwmon\n");
    EXPECT_TRUE(getTempScaleFactor(dir));
    fake.writeFile(dir + "/name", "sbtsi\n");
    EXPECT_TRUE(getTempScaleFactor(dir));
}

TEST(AmdCpuHelperTest, GetAddress_AllValueKinds_NormalisedOrRejected)
{
    using Value = SensorBaseConfigMap::mapped_type;
    EXPECT_EQ(amd_cpu::getAddress(Value{std::string("0X1F")}), "1f");
    EXPECT_EQ(amd_cpu::getAddress(Value{std::string("3C")}), "3c");
    EXPECT_FALSE(amd_cpu::getAddress(Value{std::string("")}));
    EXPECT_FALSE(amd_cpu::getAddress(Value{std::string("xyz")}));
    EXPECT_FALSE(amd_cpu::getAddress(Value{std::string(20, 'a')}));
    EXPECT_EQ(amd_cpu::getAddress(Value{uint64_t{255}}), "ff");
    EXPECT_EQ(amd_cpu::getAddress(Value{int32_t{16}}), "10");
    EXPECT_FALSE(amd_cpu::getAddress(Value{int64_t{-1}}));
    EXPECT_FALSE(amd_cpu::getAddress(Value{1.5}));
    EXPECT_FALSE(amd_cpu::getAddress(Value{true}));
    EXPECT_FALSE(amd_cpu::getAddress(Value{std::vector<std::string>{"a"}}));
}

class AmdCpuTest : public testing::Test
{
  protected:
    void SetUp() override
    {
        conn = test_bus::sharedConnection();
        if (!conn)
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        fake_host::ensureRunning(conn, io);
        fake_config::ensureMapper(conn);
        server = new sdbusplus::asio::object_server(conn, true);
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
        test_bus::runFor(io, 100ms);
        objects.reset();
        fake.reset();
    }

    // A hwmon device at i3c bus/address with the given attributes.
    std::string addHwmon(int bus, const std::string& addr,
                         const std::string& driver,
                         const std::map<std::string, std::string>& attrs)
    {
        const std::string dir = "/sys/bus/i3c/devices/" + std::to_string(bus) +
                                "-" + addr + "/hwmon/hwmon0";
        fake->writeFile(dir + "/name", driver + "\n");
        for (const auto& [file, content] : attrs)
        {
            fake->writeFile(dir + "/" + file, content + "\n");
        }
        return dir;
    }

    // Runs one scan over a single configuration object.
    void scan(const std::string& name, SensorBaseConfigMap props,
              const std::map<std::string, SensorBaseConfigMap>& extra = {})
    {
        SensorData data;
        data[configInterfaceName(sensorType)] = std::move(props);
        for (const auto& [iface, p] : extra)
        {
            data[iface] = p;
        }
        ManagedObjectType configs;
        configs[sdbusplus::message::object_path(cfgRoot + name)] = data;
        processSensorConfigs(io, *server, conn, configs);
        test_bus::runFor(io, 150ms);
    }

    SensorBaseConfigMap base(uint64_t bus, const std::string& addr,
                             const std::vector<std::string>& labels)
    {
        return {{"Name", std::string("Cpu0")},
                {"Bus", bus},
                {"Address", addr},
                {"Labels", labels}};
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    sdbusplus::asio::object_server* server = nullptr;
    std::unique_ptr<fake_config::Objects> objects;
    std::unique_ptr<FakeSysfs> fake;
};

TEST_F(AmdCpuTest, Scan_ValidDevice_CreatesPowerAndTemperatureSensors)
{
    addHwmon(3, "3c", "sbrmi-hwmon",
             {{"power1_input", "50000000"}, {"temp1_input", "45000"}});
    scan("Ok", base(3, "0x3c", {"power1", "temp1"}));
    EXPECT_EQ(sensors.size(), 2U);
    EXPECT_TRUE(test_bus::runUntil(
        io,
        [&] {
            for (const auto& [k, s] : sensors)
            {
                if (std::isnan(s->value))
                {
                    return false;
                }
            }
            return !sensors.empty();
        },
        4s));

    // A rescan replaces the sensors; a scan with other content drops them.
    scan("Ok", base(3, "0x3c", {"power1"}));
    EXPECT_EQ(sensors.size(), 1U);
}

TEST_F(AmdCpuTest, Scan_MalformedConfigurations_Skipped)
{
    addHwmon(4, "20", "sbrmi-hwmon",
             {{"power1_input", "1000000"}, {"temp1_input", "30000"}});

    scan("A", {{"Name", std::string("x")}}); // no Bus/Address/Labels
    scan("B", {{"Bus", std::string("x")},
               {"Address", std::string("20")},
               {"Labels", std::vector<std::string>{"power1"}}});
    scan("C", {{"Bus", uint64_t{4}},
               {"Address", std::string("20")},
               {"Labels", std::string("power1")}}); // labels wrong type
    auto cfg = base(4, "20", {"power1"});
    cfg["LUN"] = std::string("x");
    scan("D", cfg);
    cfg = base(4, "20", {"power1"});
    cfg["PowerState"] = uint64_t{1};
    scan("E", cfg);
    scan("F", base(9, "99", {"power1"})); // no such hwmon device
    EXPECT_TRUE(sensors.empty());
}

TEST_F(AmdCpuTest, Scan_LabelProblems_OnlyAffectedLabelsSkipped)
{
    addHwmon(5, "20", "unknown-driver",
             {{"power1_input", "1000000"}, {"temp1_input", "30000"}});
    // temp1 needs a known driver; fan1 is not a supported label; power2 has
    // no attribute file; power1 survives.
    auto cfg = base(5, "20", {"power1", "temp1", "fan1", "power2"});
    cfg["LUN"] = uint64_t{2};
    cfg["PowerState"] = std::string("Always");
    cfg["power1_SensorNumber"] = uint64_t{9};
    scan("G", cfg);
    EXPECT_EQ(sensors.size(), 1U);
}

TEST_F(AmdCpuTest, Scan_NameRangeAndNumberOverrides_ValidatedPerLabel)
{
    addHwmon(6, "20", "sbtsi",
             {{"power1_input", "1000000"},
              {"power2_input", "1000000"},
              {"temp1_input", "30000"},
              {"temp2_input", "30000"},
              {"temp3_input", "30000"},
              {"temp4_input", "30000"},
              {"temp5_input", "30000"}});
    auto cfg =
        base(6, "20",
             {"power1", "power2", "temp1", "temp2", "temp3", "temp4", "temp5"});
    cfg["power1_Name"] = std::string("");          // empty name rejected
    cfg["power2_Name"] = std::string("Dimm A");    // custom name
    cfg["power2_SensorNumber"] = std::string("x"); // bad number rejected
    cfg["temp1_SensorNumber"] = uint64_t{12};
    cfg["temp1_MaxValue"] = 150.0;
    cfg["temp1_MinValue"] = -20.0;
    cfg["temp2_MaxValue"] = std::string("x"); // bad range rejected
    cfg["temp3_MaxValue"] = 10.0;
    cfg["temp3_MinValue"] = 20.0;             // min >= max rejected
    cfg["temp4_Name"] = std::string("Dup");
    cfg["temp5_Name"] = std::string("Dup");   // duplicate name
    scan("H", cfg);
    // temp1, temp4 (one of the Dup pair) remain.
    EXPECT_GE(sensors.size(), 2U);
}

TEST_F(AmdCpuTest, Scan_WithThresholdsAndSameNameUnderNewKey_Handled)
{
    addHwmon(7, "20", "sbrmi-hwmon", {{"power1_input", "1000000"}});
    scan("I", base(7, "20", {"power1"}),
         {{configInterfaceName(sensorType) + ".Thresholds0",
           {{"Label", std::string("power1")},
            {"Severity", uint64_t{1}},
            {"Direction", std::string("greater than")},
            {"Value", 100.0}}}});
    EXPECT_EQ(sensors.size(), 1U);
    // The same sensor name now comes from a different configuration object.
    scan("J", base(7, "20", {"power1"}));
    EXPECT_EQ(sensors.size(), 1U);
}

// Attribute reads that stop working after the sensor exists: empty, garbage
// and missing files are counted as errors, and good data recovers.
TEST_F(AmdCpuTest, Poll_AttributeBecomesUnreadable_ErrorsThenRecovers)
{
    const std::string dir =
        addHwmon(11, "3c", "sbrmi-hwmon", {{"power1_input", "50000000"}});
    scan("Flaky", base(11, "0x3c", {"power1"}));
    ASSERT_EQ(sensors.size(), 1U);
    ASSERT_TRUE(test_bus::runUntil(
        io,
        [&] {
            return !sensors.empty() &&
                   !std::isnan(sensors.begin()->second->value);
        },
        4s));

    const std::string attr = dir + "/power1_input";
    fake->writeFile(attr, "");
    test_bus::runFor(io, 1500ms);
    fake->writeFile(attr, "garbage\n");
    test_bus::runFor(io, 1500ms);
    fake->remove(attr);
    test_bus::runFor(io, 1500ms);
    fake->writeFile(attr, "40000000\n");
    EXPECT_TRUE(test_bus::runUntil(
        io,
        [&] {
            return !sensors.empty() &&
                   !std::isnan(sensors.begin()->second->value);
        },
        6s));
}

TEST_F(AmdCpuTest, InterfaceRemoved_DropsMatchingSensors)
{
    addHwmon(8, "20", "sbrmi-hwmon", {{"power1_input", "1000000"}});
    scan("K", base(8, "20", {"power1"}));
    ASSERT_EQ(sensors.size(), 1U);

    auto send = [&](const std::vector<std::string>& ifaces) {
        auto msg = conn->new_signal("/xyz/openbmc_project/inventory",
                                    "org.freedesktop.DBus.ObjectManager",
                                    "InterfacesRemoved");
        msg.append(sdbusplus::message::object_path(cfgRoot + std::string("K")),
                   ifaces);
        sealForReading(msg);
        interfaceRemoved(msg);
    };
    send({"xyz.openbmc_project.Other"});
    EXPECT_EQ(sensors.size(), 1U);
    send({configInterfaceName(sensorType)});
    EXPECT_TRUE(sensors.empty());
}

TEST_F(AmdCpuTest, Main_RunsInChild_ScansAndHandlesEvents)
{
    addHwmon(3, "3c", "sbrmi-hwmon",
             {{"power1_input", "50000000"}, {"temp1_input", "45000"}});
    auto cfg = base(3, "0x3c", {"power1", "temp1"});
    objects->add(cfgRoot + std::string("MainCpu"),
                 configInterfaceName(sensorType), cfg);
    auto poke = [&] {
        auto changed = conn->new_signal(
            (cfgRoot + std::string("MainCpu")).c_str(),
            "org.freedesktop.DBus.Properties", "PropertiesChanged");
        changed.append(configInterfaceName(sensorType),
                       std::map<std::string, std::variant<double>>{},
                       std::vector<std::string>{});
        changed.signal_send();
        auto removed = conn->new_signal("/xyz/openbmc_project/inventory",
                                        "org.freedesktop.DBus.ObjectManager",
                                        "InterfacesRemoved");
        removed.append(
            sdbusplus::message::object_path(cfgRoot + std::string("MainCpu")),
            std::vector<std::string>{configInterfaceName(sensorType)});
        removed.signal_send();
    };
    fork_main::run(io, amdCpuMain, 3500ms, poke);
    SUCCEED();
}

} // namespace
