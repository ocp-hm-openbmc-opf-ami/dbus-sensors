#include "../damaged-sensor/DamagedSensor.hpp"
#include "DeviceMgmt.hpp"
#include "ForkMain.hpp"
#include "SensorPaths.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"
#include "sensor.hpp"

#include <boost/asio/error.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/container/flat_map.hpp>
#include <boost/container/flat_set.hpp>
#include <boost/system/error_code.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus.hpp>
#include <sdbusplus/bus/match.hpp>
#include <sdbusplus/message.hpp>
#include <sdbusplus/message/native_types.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <ios>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <regex>
#include <string>
#include <system_error>
#include <utility>
#include <variant>
#include <vector>

// DamagedMain.cpp keeps its helpers file-static and its main() never returns.
// Compile it into this test with main() renamed so that buildSensorConfigMap(),
// createSensors() and interfaceRemoved() are reachable. The renamed main()
// falls off the end of its try block, hence -Wreturn-type is silenced.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#define main damagedMain
#include "../damaged-sensor/DamagedMain.cpp"
#undef main
#pragma GCC diagnostic pop

#include <gtest/gtest.h>

namespace
{

using namespace std::chrono_literals;

using SensorMap =
    boost::container::flat_map<std::string, std::shared_ptr<DamagedSensor>>;

constexpr const char* tmp75Iface = "xyz.openbmc_project.Configuration.TMP75";
constexpr const char* lm75aIface = "xyz.openbmc_project.Configuration.LM75A";
constexpr const char* configBase =
    "/xyz/openbmc_project/inventory/system/board/DT/";
constexpr const char* temperaturePath =
    "/xyz/openbmc_project/sensors/temperature/";

SensorBaseConfigMap busAddr(uint64_t bus, uint64_t addr)
{
    SensorBaseConfigMap cfg;
    cfg["Bus"] = bus;
    cfg["Address"] = addr;
    return cfg;
}

// ---------------------------------------------------------------------------
// checkSysfsAttributesExist() (DamagedSensor.hpp)
// ---------------------------------------------------------------------------

TEST(DamagedSysfsTest, CheckSysfsAttributesExist_NoHwmon_DeviceReported)
{
    ManagedObjectType configs;
    configs[sdbusplus::message::object_path("/cfg/a")][tmp75Iface] =
        busAddr(3000, 0x48);

    auto devices = checkSysfsAttributesExist(configs);

    ASSERT_EQ(devices.size(), 1U);
    EXPECT_EQ(devices.begin()->first, 3000U);
    EXPECT_EQ(devices.begin()->second, 0x48U);
}

TEST(DamagedSysfsTest, CheckSysfsAttributesExist_MissingOrInvalidKeys_Skipped)
{
    ManagedObjectType configs;
    SensorBaseConfigMap noAddress;
    noAddress["Bus"] = uint64_t{3001};
    SensorBaseConfigMap noBus;
    noBus["Address"] = uint64_t{0x48};
    SensorBaseConfigMap stringBus;
    stringBus["Bus"] = std::string("3002");
    stringBus["Address"] = uint64_t{0x48};
    SensorBaseConfigMap doubleAddress;
    doubleAddress["Bus"] = uint64_t{3003};
    doubleAddress["Address"] = 72.0;

    configs[sdbusplus::message::object_path("/cfg/a")][tmp75Iface] = noAddress;
    configs[sdbusplus::message::object_path("/cfg/b")][tmp75Iface] = noBus;
    configs[sdbusplus::message::object_path("/cfg/c")][tmp75Iface] = stringBus;
    configs[sdbusplus::message::object_path("/cfg/d")][tmp75Iface] =
        doubleAddress;

    EXPECT_TRUE(checkSysfsAttributesExist(configs).empty());
}

TEST(DamagedSysfsTest, CheckSysfsAttributesExist_SameBus_FirstAddressKept)
{
    // The result is keyed by bus only, so a second device on the same bus is
    // silently dropped.
    ManagedObjectType configs;
    configs[sdbusplus::message::object_path("/cfg/a")][tmp75Iface] =
        busAddr(3010, 0x48);
    configs[sdbusplus::message::object_path("/cfg/b")][tmp75Iface] =
        busAddr(3010, 0x49);

    auto devices = checkSysfsAttributesExist(configs);

    ASSERT_EQ(devices.size(), 1U);
    EXPECT_EQ(devices.at(3010), 0x48U);
}

// ---------------------------------------------------------------------------
// buildSensorConfigMap() (DamagedMain.cpp)
// ---------------------------------------------------------------------------

TEST(DamagedConfigMapTest, BuildSensorConfigMap_ValidEntry_AllFieldsCopied)
{
    ManagedObjectType configs;
    auto cfg = busAddr(7, 0x4c);
    cfg["Name"] = std::string("Main");
    cfg["Name1"] = std::string("Second");
    cfg["Name2"] = std::string("Third");
    auto& data = configs[sdbusplus::message::object_path("/cfg/main")];
    data[tmp75Iface] = cfg;
    data[std::string(tmp75Iface) + ".Thresholds0"] = SensorBaseConfigMap{};

    auto configMap = buildSensorConfigMap(configs);

    ASSERT_EQ(configMap.size(), 1U);
    auto it = configMap.find({7, 0x4c});
    ASSERT_NE(it, configMap.end());
    EXPECT_EQ(it->second.sensorPath, "/cfg/main");
    EXPECT_EQ(it->second.interface, tmp75Iface);
    EXPECT_EQ(it->second.sensorData.size(), 2U);
    EXPECT_EQ(it->second.config.size(), 5U);
    EXPECT_EQ(it->second.name,
              (std::vector<std::string>{"Main", "Second", "Third"}));
}

TEST(DamagedConfigMapTest, BuildSensorConfigMap_InvalidAndDuplicate_Skipped)
{
    ManagedObjectType configs;
    SensorBaseConfigMap noAddress;
    noAddress["Bus"] = uint64_t{1};
    SensorBaseConfigMap stringAddress;
    stringAddress["Bus"] = uint64_t{2};
    stringAddress["Address"] = std::string("0x48");
    auto first = busAddr(3, 0x48);
    first["Name"] = std::string("First");
    auto second = busAddr(3, 0x48);
    second["Name"] = std::string("Second");
    auto noName = busAddr(4, 0x48);

    configs[sdbusplus::message::object_path("/cfg/a")][tmp75Iface] = noAddress;
    configs[sdbusplus::message::object_path("/cfg/b")][tmp75Iface] =
        stringAddress;
    configs[sdbusplus::message::object_path("/cfg/c")][tmp75Iface] = first;
    configs[sdbusplus::message::object_path("/cfg/d")][tmp75Iface] = second;
    configs[sdbusplus::message::object_path("/cfg/e")][tmp75Iface] = noName;

    auto configMap = buildSensorConfigMap(configs);

    ASSERT_EQ(configMap.size(), 2U);
    // The first entry (by object path order) wins for a duplicate key.
    EXPECT_EQ(configMap.at({3, 0x48}).sensorPath, "/cfg/c");
    EXPECT_EQ(configMap.at({3, 0x48}).name,
              (std::vector<std::string>{"First"}));
    // Name is optional for the map itself.
    EXPECT_TRUE(configMap.at({4, 0x48}).name.empty());
}

TEST(DamagedConfigMapTest, SensorConfigKey_LessThan_OrdersByBusThenAddress)
{
    EXPECT_TRUE((SensorConfigKey{1, 9} < SensorConfigKey{2, 0}));
    EXPECT_FALSE((SensorConfigKey{2, 0} < SensorConfigKey{1, 9}));
    EXPECT_TRUE((SensorConfigKey{1, 1} < SensorConfigKey{1, 2}));
    EXPECT_FALSE((SensorConfigKey{1, 2} < SensorConfigKey{1, 2}));
}

// ---------------------------------------------------------------------------
// D-Bus backed tests: DamagedSensor, createSensors(), interfaceRemoved()
// ---------------------------------------------------------------------------

// Object path -> configuration interfaces served by the fake ObjectMapper.
std::map<std::string, std::vector<std::string>>& mapperObjects()
{
    static std::map<std::string, std::vector<std::string>> objects;
    return objects;
}

class DamagedSensorDbusTest : public testing::Test
{
  protected:
    static void SetUpTestSuite()
    {
        if (conn() && server == nullptr)
        {
            // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
            server = new sdbusplus::asio::object_server(conn());
        }
    }

    void SetUp() override
    {
        if (!conn())
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
    }

    // A named, binary-lifetime copy: production APIs take the connection by
    // non-const reference and async callbacks capture that reference.
    static std::shared_ptr<sdbusplus::asio::connection>& conn()
    {
        static std::shared_ptr<sdbusplus::asio::connection> shared =
            test_bus::sharedConnection();
        return shared;
    }

    static boost::asio::io_context& io()
    {
        return test_bus::sharedIo();
    }

    static bool runUntil(const std::function<bool()>& pred,
                         std::chrono::milliseconds timeout = 5s)
    {
        return test_bus::runUntil(io(), pred, timeout);
    }

    template <typename T>
    static std::optional<T> getProperty(const std::string& path,
                                        const std::string& iface,
                                        const std::string& name)
    {
        auto state = std::make_shared<std::pair<bool, std::optional<T>>>();
        conn()->async_method_call(
            [state](const boost::system::error_code& ec,
                    const std::variant<T>& reply) {
                if (!ec)
                {
                    state->second = std::get<T>(reply);
                }
                state->first = true;
            },
            conn()->get_unique_name(), path, "org.freedesktop.DBus.Properties",
            "Get", iface, name);
        runUntil([state] { return state->first; });
        return state->second;
    }

    static std::shared_ptr<DamagedSensor> makeSensor(
        const std::string& sensorName, const std::string& configPath,
        std::vector<thresholds::Threshold>&& sensorThresholds = {})
    {
        return std::make_shared<DamagedSensor>(
            "", "TMP75", *server, conn(), io(), sensorName,
            std::move(sensorThresholds), configPath);
    }

    // Registers the fake ObjectMapper once for the rest of the binary.
    static void ensureMapper()
    {
        static bool registered = false;
        if (registered)
        {
            return;
        }
        registered = true;
        test_bus::requestName(*conn(), mapper::busName);
        auto iface = server->add_interface(mapper::path, mapper::interface);
        iface->register_method(
            mapper::subtree,
            [](const std::string&, int32_t,
               const std::vector<std::string>&) -> GetSubTreeType {
                const std::string owner = conn()->get_unique_name();
                GetSubTreeType ret;
                for (const auto& [path, ifaces] : mapperObjects())
                {
                    ret.emplace_back(
                        path,
                        std::vector<
                            std::pair<std::string, std::vector<std::string>>>{
                            {owner, ifaces}});
                }
                return ret;
            });
        iface->initialize();
    }

    // Publishes one configuration interface and advertises it via the mapper.
    static void addConfig(
        const std::string& path, const std::string& ifaceName,
        const std::function<void(sdbusplus::asio::dbus_interface&)>& fill)
    {
        auto iface = server->add_interface(path, ifaceName);
        fill(*iface);
        iface->initialize();
        mapperObjects()[path].push_back(ifaceName);
    }

    static void addSensorConfig(
        const std::string& leaf, const std::string& ifaceName,
        const std::string& sensorName, uint64_t bus, uint64_t addr)
    {
        addConfig(configBase + leaf, ifaceName,
                  [&](sdbusplus::asio::dbus_interface& iface) {
                      iface.register_property("Name", sensorName);
                      iface.register_property("Bus", bus);
                      iface.register_property("Address", addr);
                  });
    }

    static sdbusplus::asio::object_server* server;
};

sdbusplus::asio::object_server* DamagedSensorDbusTest::server = nullptr;

// The daemon's main(), run in a forked child (see ForkMain.hpp) so its
// start-up code and signal/timer handlers are exercised.
TEST_F(DamagedSensorDbusTest, Main_RunsInChild_StartsAndStops)
{
    fork_main::run(test_bus::sharedIo(), damagedMain,
                   std::chrono::milliseconds(6500), [] {
                       for (const auto& [type, dt] : sensorTypes)
                       {
                           fork_main::pokeConfig(type);
                       }
                   });
    SUCCEED();
}

TEST_F(DamagedSensorDbusTest, Constructor_Thresholds_PublishesInterfaces)
{
    std::vector<thresholds::Threshold> th;
    th.emplace_back(thresholds::Level::WARNING, thresholds::Direction::HIGH,
                    80.0);
    auto sensor = makeSensor("Damaged Direct", configBase + std::string("D"),
                             std::move(th));
    const std::string objPath = temperaturePath + std::string("Damaged_Direct");

    EXPECT_EQ(sensor->name, "Damaged_Direct");
    EXPECT_EQ(sensor->configInterface, tmp75Iface);
    EXPECT_EQ(getProperty<std::string>(
                  objPath, "xyz.openbmc_project.Sensor.Value", "Unit"),
              std::string(sensor_paths::unitDegreesC));
    EXPECT_EQ(getProperty<double>(objPath, "xyz.openbmc_project.Sensor.Value",
                                  "MaxValue"),
              127.0);
    EXPECT_EQ(getProperty<double>(objPath, "xyz.openbmc_project.Sensor.Value",
                                  "MinValue"),
              -128.0);
    EXPECT_EQ(getProperty<double>(objPath,
                                  "xyz.openbmc_project.Sensor.Threshold."
                                  "Warning",
                                  "WarningHigh"),
              80.0);

    // PowerState::always: setupRead() leaves the sensor untouched.
    sensor->setupRead();
    EXPECT_TRUE(std::isnan(sensor->value));

    // updateValue() goes through the DamagedSensor::checkThresholds override.
    sensor->updateValue(90.0);
    EXPECT_DOUBLE_EQ(sensor->value, 90.0);
    EXPECT_EQ(getProperty<bool>(objPath,
                                "xyz.openbmc_project.Sensor.Threshold.Warning",
                                "WarningAlarmHigh"),
              true);

    // The destructor removes the interfaces from the object server.
    sensor.reset();
    EXPECT_FALSE(getProperty<std::string>(
                     objPath, "xyz.openbmc_project.Sensor.Value", "Unit")
                     .has_value());
}

TEST_F(DamagedSensorDbusTest, SetupRead_PowerOff_MarksUnavailableAndNaN)
{
    auto sensor = makeSensor("Damaged Power", configBase + std::string("P"));
    const std::string objPath = temperaturePath + std::string("Damaged_Power");
    sensor->updateValue(30.0);
    ASSERT_DOUBLE_EQ(sensor->value, 30.0);

    // No host state service exists on the test bus, so power stays off.
    setupPowerMatch(conn());
    ASSERT_FALSE(isPowerOn());
    sensor->readState = PowerState::on;

    sensor->setupRead();

    EXPECT_TRUE(std::isnan(sensor->value));
    EXPECT_EQ(getProperty<bool>(objPath, availableInterfaceName, "Available"),
              false);
}

TEST_F(DamagedSensorDbusTest, CreateSensors_FakeConfig_CreatesDamagedDevices)
{
    ensureMapper();
    addSensorConfig("Damaged_1", tmp75Iface, "Damaged 1", 900, 0x48);
    addConfig(configBase + std::string("Damaged_1"),
              std::string(tmp75Iface) + ".Thresholds0",
              [](sdbusplus::asio::dbus_interface& iface) {
                  iface.register_property("Direction",
                                          std::string("greater than"));
                  iface.register_property("Name", std::string("upper"));
                  iface.register_property("Severity", 0.0);
                  iface.register_property("Value", 80.0);
              });
    // Bus/Address but no Name: skipped by createSensors().
    addConfig(configBase + std::string("NoName"), tmp75Iface,
              [](sdbusplus::asio::dbus_interface& iface) {
                  iface.register_property("Bus", uint64_t{901});
                  iface.register_property("Address", uint64_t{0x48});
              });
    // Malformed threshold (no Severity): logged, sensor still created.
    addSensorConfig("Damaged_3", lm75aIface, "Damaged 3", 902, 0x49);
    addConfig(configBase + std::string("Damaged_3"),
              std::string(lm75aIface) + ".Thresholds0",
              [](sdbusplus::asio::dbus_interface& iface) {
                  iface.register_property("Direction",
                                          std::string("less than"));
                  iface.register_property("Value", 5.0);
              });
    // Non-integer Bus: rejected by both config scanners.
    addConfig(configBase + std::string("BadBus"), tmp75Iface,
              [](sdbusplus::asio::dbus_interface& iface) {
                  iface.register_property("Name", std::string("Bad Bus"));
                  iface.register_property("Bus", std::string("nine"));
                  iface.register_property("Address", uint64_t{0x48});
              });
    // "Dup A" and "Dup_A" map to the same D-Bus object path: the second
    // construction throws and is caught.
    addSensorConfig("DupSpace", tmp75Iface, "Dup A", 910, 0x48);
    addSensorConfig("DupUnderscore", tmp75Iface, "Dup_A", 911, 0x48);
    // Same bus/address twice: the first object path wins.
    addSensorConfig("Key1", tmp75Iface, "Key One", 920, 0x4c);
    addSensorConfig("Key2", tmp75Iface, "Key Two", 920, 0x4c);

    SensorMap sensors;
    createSensors(io(), *server, sensors, conn(), nullptr, false);
    ASSERT_TRUE(runUntil([&sensors] { return sensors.contains("Key One"); }));

    ASSERT_TRUE(sensors.contains("Damaged 1"));
    const auto first = sensors["Damaged 1"];
    ASSERT_NE(first, nullptr);
    EXPECT_EQ(first->name, "Damaged_1");
    EXPECT_EQ(first->configurationPath, configBase + std::string("Damaged_1"));
    EXPECT_EQ(first->configInterface, tmp75Iface);
    // The parsed threshold plus the NaN opposite added by
    // Sensor::fillMissingThresholds().
    ASSERT_EQ(first->thresholds.size(), 2U);
    EXPECT_EQ(first->thresholds[0].level, thresholds::Level::WARNING);
    EXPECT_EQ(first->thresholds[0].direction, thresholds::Direction::HIGH);
    EXPECT_DOUBLE_EQ(first->thresholds[0].value, 80.0);
    EXPECT_EQ(first->thresholds[1].direction, thresholds::Direction::LOW);
    EXPECT_TRUE(std::isnan(first->thresholds[1].value));
    EXPECT_EQ(getProperty<double>(temperaturePath + std::string("Damaged_1"),
                                  "xyz.openbmc_project.Sensor.Value",
                                  "MaxValue"),
              127.0);

    ASSERT_NE(sensors["Damaged 3"], nullptr);
    EXPECT_EQ(sensors["Damaged 3"]->configInterface, lm75aIface);
    EXPECT_TRUE(sensors["Damaged 3"]->thresholds.empty());

    ASSERT_NE(sensors["Dup A"], nullptr);
    ASSERT_TRUE(sensors.contains("Dup_A"));
    EXPECT_EQ(sensors["Dup_A"], nullptr);

    EXPECT_NE(sensors["Key One"], nullptr);
    EXPECT_FALSE(sensors.contains("Key Two"));
    EXPECT_FALSE(sensors.contains("Bad Bus"));
    EXPECT_EQ(sensors.size(), 5U);

    // A rescan keeps existing sensors and only adds new devices.
    addSensorConfig("Late", tmp75Iface, "Damaged Late", 930, 0x48);
    auto changed = std::make_shared<boost::container::flat_set<std::string>>();
    createSensors(io(), *server, sensors, conn(), changed, false);
    ASSERT_TRUE(
        runUntil([&sensors] { return sensors.contains("Damaged Late"); }));
    EXPECT_EQ(sensors["Damaged 1"], first);
    EXPECT_NE(sensors["Damaged Late"], nullptr);
    EXPECT_EQ(sensors["Dup_A"], nullptr);
}

TEST_F(DamagedSensorDbusTest, InterfaceRemoved_Signals_MatchingSensorErased)
{
    const std::string keepPath = configBase + std::string("RemovedKeep");
    const std::string gonePath = configBase + std::string("RemovedGone");
    SensorMap sensors;
    sensors["Keep"] = makeSensor("Removed Keep", keepPath);
    sensors["Gone"] = makeSensor("Removed Gone", gonePath);
    sensors["Null"] = nullptr;

    const std::string signalPath = "/xyz/openbmc_project/test/damaged";
    int calls = 0;
    sdbusplus::bus::match_t match(
        static_cast<sdbusplus::bus_t&>(*conn()),
        "type='signal',member='InterfacesRemoved',path='" + signalPath + "'",
        [&sensors, &calls](sdbusplus::message_t& msg) {
            interfaceRemoved(msg, sensors);
            ++calls;
        });

    auto emitRemoved =
        [&signalPath](const std::string& path, const std::string& iface) {
            auto msg = conn()->new_signal(signalPath.c_str(),
                                          "org.freedesktop.DBus.ObjectManager",
                                          "InterfacesRemoved");
            msg.append(sdbusplus::message::object_path(path),
                       std::vector<std::string>{iface});
            msg.signal_send();
        };

    // Same path but a different interface: kept.
    emitRemoved(keepPath, "xyz.openbmc_project.Configuration.Other");
    // Matching path and configuration interface: erased.
    emitRemoved(gonePath, tmp75Iface);

    ASSERT_TRUE(runUntil([&calls] { return calls == 2; }));
    EXPECT_EQ(sensors.size(), 2U);
    EXPECT_TRUE(sensors.contains("Keep"));
    EXPECT_TRUE(sensors.contains("Null"));
    EXPECT_FALSE(sensors.contains("Gone"));
}

TEST_F(DamagedSensorDbusTest, InterfaceRemoved_MethodError_Ignored)
{
    SensorMap sensors;
    sensors["Keep"] = makeSensor("Error Keep", configBase + std::string("Err"));

    // Calling an unknown object on ourselves yields a method error reply.
    auto call = conn()->new_method_call(conn()->get_unique_name().c_str(),
                                        "/xyz/openbmc_project/test/none",
                                        "org.example.None", "Nothing");
    bool done = false;
    bool wasError = false;
    conn()->async_send(call, [&sensors, &done,
                              &wasError](boost::system::error_code,
                                         sdbusplus::message_t& reply) {
        wasError = reply.is_method_error();
        interfaceRemoved(reply, sensors);
        done = true;
    });

    ASSERT_TRUE(runUntil([&done] { return done; }));
    EXPECT_TRUE(wasError);
    EXPECT_EQ(sensors.size(), 1U);
    EXPECT_NE(sensors["Keep"], nullptr);
}

} // namespace
