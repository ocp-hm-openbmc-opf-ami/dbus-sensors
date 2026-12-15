#include "DigitalDiscrete.hpp"
#include "ForkMain.hpp"
#include "QuickExit.hpp"
#include "TestBus.hpp"
#include "Utils.hpp"
#include "VariantVisitors.hpp"

#include <boost/algorithm/string/case_conv.hpp>
#include <boost/algorithm/string/predicate.hpp>
#include <boost/algorithm/string/replace.hpp>
#include <boost/asio/error.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/container/flat_map.hpp>
#include <boost/container/flat_set.hpp>
#include <boost/system/error_code.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus/match.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <regex>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

// The SEL worker thread started by addSelEntry() never terminates.
QUICK_EXIT_AFTER_TESTS();

// DigitalDiscreteMain.cpp keeps createSensors() next to a main() that never
// returns. Compile it into this test with main() renamed; the renamed
// function has no return statement, hence -Wreturn-type is silenced.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#define main digitalDiscreteMain
#include "../digital/DigitalDiscreteMain.cpp"
#undef main
#pragma GCC diagnostic pop

#include <gtest/gtest.h>

namespace
{

using namespace std::chrono_literals;

using SensorMap =
    boost::container::flat_map<std::string, std::shared_ptr<DigitalDiscrete>>;

constexpr const char* digitalIface =
    "xyz.openbmc_project.Configuration.Digital";
constexpr const char* configBase =
    "/xyz/openbmc_project/inventory/system/board/DG/";
constexpr const char* statePath = "/xyz/openbmc_project/sensors/chassisstate/";
constexpr const char* stateIface = "xyz.openbmc_project.Sensor.State";
constexpr const char* hostPath = "/xyz/openbmc_project/state/host0";
constexpr const char* hostIfaceName = "xyz.openbmc_project.State.Host";
constexpr const char* hostRunning =
    "xyz.openbmc_project.State.Host.HostState.Running";
constexpr const char* hostOff = "xyz.openbmc_project.State.Host.HostState.Off";

struct SelRecord
{
    std::string message;
    std::string path;
    std::vector<uint8_t> eventData;
    bool isAssert;
    uint16_t generatorId;
    std::map<std::string, std::string> additionalData;
};

std::vector<SelRecord>& selRecords()
{
    static std::vector<SelRecord> records;
    return records;
}

// Object path -> configuration interfaces served by the fake ObjectMapper.
std::map<std::string, std::vector<std::string>>& mapperObjects()
{
    static std::map<std::string, std::vector<std::string>> objects;
    return objects;
}

class DigitalDiscreteTest : public testing::Test
{
  protected:
    static void SetUpTestSuite()
    {
        if (!conn() || objServer != nullptr)
        {
            return;
        }
        // NOLINTBEGIN(cppcoreguidelines-owning-memory)
        objServer = new sdbusplus::asio::object_server(conn());
        // Fake host state service; DigitalDiscrete::monitorState() matches
        // its PropertiesChanged signals.
        test_bus::requestName(*conn(), "xyz.openbmc_project.State.Host");
        hostIface = new std::shared_ptr<sdbusplus::asio::dbus_interface>(
            objServer->add_interface(hostPath, hostIfaceName));
        // NOLINTEND(cppcoreguidelines-owning-memory)
        (*hostIface)
            ->register_property("CurrentHostState", std::string(hostOff));
        (*hostIface)
            ->register_property(
                "RequestedHostTransition",
                std::string("xyz.openbmc_project.State.Host.Transition.Off"));
        (*hostIface)->initialize();

        // Fake IPMI SEL logger; addSelEntry() reaches it through the
        // SelWorker thread and its own connection.
        test_bus::requestName(*conn(), "xyz.openbmc_project.Logging.IPMI");
        auto sel = objServer->add_interface("/xyz/openbmc_project/Logging/IPMI",
                                            "xyz.openbmc_project.Logging.IPMI");
        sel->register_method(
            "IpmiSelAdd",
            [](const std::string& message, const std::string& path,
               const std::vector<uint8_t>& eventData, bool isAssert,
               uint16_t generatorId,
               const std::map<std::string, std::string>& additionalData)
                -> uint16_t {
                selRecords().push_back({message, path, eventData, isAssert,
                                        generatorId, additionalData});
                return static_cast<uint16_t>(selRecords().size());
            });
        sel->initialize();

        // Fake ObjectMapper for createSensors().
        test_bus::requestName(*conn(), mapper::busName);
        auto mapperIface =
            objServer->add_interface(mapper::path, mapper::interface);
        mapperIface->register_method(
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
        mapperIface->initialize();

        // Let the initial PropertiesChanged signals drain before any sensor
        // match exists.
        test_bus::runFor(io(), 200ms);
    }

    void SetUp() override
    {
        if (!conn())
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        selRecords().clear();
    }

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

    static std::shared_ptr<DigitalDiscrete> makeSensor(
        const std::string& sensorName, unsigned int eventType,
        unsigned int subType = 0)
    {
        return std::make_shared<DigitalDiscrete>(
            *objServer, conn(), io(), sensorName,
            configBase + std::string("Direct"), eventType, subType);
    }

    static void setHostState(const std::string& state)
    {
        (*hostIface)->set_property("CurrentHostState", state);
    }

    static void addConfig(
        const std::string& leaf, const std::string& ifaceName,
        const std::function<void(sdbusplus::asio::dbus_interface&)>& fill)
    {
        const std::string path = configBase + leaf;
        auto iface = objServer->add_interface(path, ifaceName);
        fill(*iface);
        iface->initialize();
        mapperObjects()[path].push_back(ifaceName);
    }

    static sdbusplus::asio::object_server* objServer;
    static std::shared_ptr<sdbusplus::asio::dbus_interface>* hostIface;
};

sdbusplus::asio::object_server* DigitalDiscreteTest::objServer = nullptr;
std::shared_ptr<sdbusplus::asio::dbus_interface>*
    DigitalDiscreteTest::hostIface = nullptr;

// The daemon's main(), run in a forked child (see ForkMain.hpp) so its
// start-up code and signal/timer handlers are exercised.
TEST_F(DigitalDiscreteTest, Main_RunsInChild_StartsAndStops)
{
    fork_main::run(test_bus::sharedIo(), digitalDiscreteMain,
                   std::chrono::milliseconds(6500), [] {
                       for (const char* type : sensorTypes)
                       {
                           fork_main::pokeConfig(type);
                       }
                   });
    SUCCEED();
}

TEST_F(DigitalDiscreteTest, Constructor_EscapedName_PublishesStateInterface)
{
    auto sensor = makeSensor("Digital Test A", 0);
    const std::string objPath = statePath + std::string("Digital_Test_A");

    EXPECT_EQ(sensor->name, "Digital_Test_A");
    EXPECT_EQ(sensor->configurationPath, configBase + std::string("Direct"));
    EXPECT_EQ(sensor->baseObj, statePath);
    EXPECT_EQ(getProperty<uint16_t>(objPath, stateIface, "State"), uint16_t{0});
    EXPECT_EQ(getProperty<uint16_t>(objPath, stateIface, "SensorNumber"),
              defaultSensorNumber);
    EXPECT_EQ(getProperty<uint8_t>(objPath, stateIface, "LUN"), defaultLun);

    // The destructor removes the interfaces again.
    sensor.reset();
    EXPECT_FALSE(
        getProperty<uint16_t>(objPath, stateIface, "State").has_value());
}

TEST_F(DigitalDiscreteTest, MonitorState_HostStateChanges_StateAndSelLogged)
{
    auto sensor = makeSensor("Digital Test B",
                             static_cast<unsigned int>(DigitalType::State), 1);
    sensor->setupRead();
    const std::string objPath = statePath + std::string("Digital_Test_B");

    setHostState(hostRunning);
    ASSERT_TRUE(runUntil([&sensor] {
        return sensor->state == 2 && selRecords().size() == 1;
    }));
    EXPECT_EQ(getProperty<uint16_t>(objPath, stateIface, "State"), uint16_t{2});
    const SelRecord& asserted = selRecords()[0];
    EXPECT_EQ(asserted.message, "Digital_Test_B logged a State Asserted");
    EXPECT_EQ(asserted.path, objPath);
    EXPECT_EQ(asserted.eventData, (std::vector<uint8_t>{0x01, 0xFF, 0xFF}));
    EXPECT_TRUE(asserted.isAssert);
    EXPECT_EQ(asserted.generatorId, selBMCGenID);
    EXPECT_EQ(asserted.additionalData.at("SENSOR_PATH"), objPath);
    EXPECT_EQ(asserted.additionalData.at("SENSOR_NUM"),
              std::to_string(defaultSensorNumber));

    setHostState(hostOff);
    ASSERT_TRUE(runUntil([&sensor] {
        return sensor->state == 1 && selRecords().size() == 2;
    }));
    EXPECT_EQ(selRecords()[1].message,
              "Digital_Test_B logged a State Deasserted");
    EXPECT_EQ(selRecords()[1].eventData,
              (std::vector<uint8_t>{0x00, 0xFF, 0xFF}));

    // A PropertiesChanged without CurrentHostState is ignored.
    (*hostIface)
        ->set_property(
            "RequestedHostTransition",
            std::string("xyz.openbmc_project.State.Host.Transition.On"));
    test_bus::runFor(io(), 500ms);
    EXPECT_EQ(sensor->state, 1);
    EXPECT_EQ(selRecords().size(), 2U);
}

TEST_F(DigitalDiscreteTest, SetupRead_NonStateTypes_NoHostMonitoring)
{
    std::vector<std::shared_ptr<DigitalDiscrete>> others;
    const std::array<unsigned int, 6> types = {
        static_cast<unsigned int>(DigitalType::Failure),
        static_cast<unsigned int>(DigitalType::Limit),
        static_cast<unsigned int>(DigitalType::Performance),
        static_cast<unsigned int>(DigitalType::Presence),
        static_cast<unsigned int>(DigitalType::Enabled),
        7U, // not a known DigitalType
    };
    for (unsigned int type : types)
    {
        others.push_back(
            makeSensor("Digital Type " + std::to_string(type), type));
        others.back()->setupRead();
    }
    // A State-type sensor acts as a control for signal delivery.
    auto control = makeSensor("Digital Control",
                              static_cast<unsigned int>(DigitalType::State));
    control->setupRead();

    setHostState(hostRunning);
    ASSERT_TRUE(runUntil([&control] { return control->state == 2; }));
    for (const auto& other : others)
    {
        EXPECT_EQ(other->state, 0) << other->name;
    }

    setHostState(hostOff);
    ASSERT_TRUE(runUntil([&control] { return control->state == 1; }));
    // Only the control sensor logs SEL entries.
    EXPECT_TRUE(runUntil([] { return selRecords().size() == 2; }));
    test_bus::runFor(io(), 200ms);
    EXPECT_EQ(selRecords().size(), 2U);
}

TEST_F(DigitalDiscreteTest, CreateSensors_FakeConfig_CreatesAndRescans)
{
    addConfig("D1", digitalIface, [](sdbusplus::asio::dbus_interface& iface) {
        iface.register_property("Name", std::string("Digital 1"));
        iface.register_property("EventType", uint64_t{3});
        iface.register_property("SubType", uint64_t{1});
    });
    addConfig("D2", digitalIface, [](sdbusplus::asio::dbus_interface& iface) {
        iface.register_property("Name", std::string("Digital 2"));
        iface.register_property("EventType", 4.0);
        iface.register_property("SubType", 0.0);
    });
    addConfig("NoName", digitalIface,
              [](sdbusplus::asio::dbus_interface& iface) {
                  iface.register_property("EventType", uint64_t{3});
                  iface.register_property("SubType", uint64_t{1});
              });
    addConfig("NoEvent", digitalIface,
              [](sdbusplus::asio::dbus_interface& iface) {
                  iface.register_property("Name", std::string("No Event"));
                  iface.register_property("SubType", uint64_t{1});
              });
    addConfig("NoSub", digitalIface,
              [](sdbusplus::asio::dbus_interface& iface) {
                  iface.register_property("Name", std::string("No Sub"));
                  iface.register_property("EventType", uint64_t{3});
              });
    // Matches the requested prefix, but lacks the exact Digital interface.
    addConfig("Other", std::string(digitalIface) + "Extra",
              [](sdbusplus::asio::dbus_interface& iface) {
                  iface.register_property("Name", std::string("Other"));
              });

    SensorMap sensors;
    createSensors(io(), *objServer, sensors, conn(), nullptr);
    ASSERT_TRUE(runUntil([&sensors] { return sensors.size() == 2; }));
    ASSERT_TRUE(sensors.contains("Digital 1"));
    ASSERT_TRUE(sensors.contains("Digital 2"));
    ASSERT_NE(sensors["Digital 1"], nullptr);
    EXPECT_EQ(sensors["Digital 1"]->name, "Digital_1");
    EXPECT_EQ(sensors["Digital 1"]->configurationPath,
              configBase + std::string("D1"));
    EXPECT_EQ(getProperty<uint16_t>(statePath + std::string("Digital_2"),
                                    stateIface, "State"),
              uint16_t{0});

    // Rescan: only signalled sensors are rebuilt, new ones are added.
    addConfig("D3", digitalIface, [](sdbusplus::asio::dbus_interface& iface) {
        iface.register_property("Name", std::string("Digital 3"));
        iface.register_property("EventType", uint64_t{9});
        iface.register_property("SubType", uint64_t{0});
    });
    std::weak_ptr<DigitalDiscrete> oldFirst = sensors["Digital 1"];
    const auto second = sensors["Digital 2"];
    auto changed = std::make_shared<boost::container::flat_set<std::string>>();
    changed->insert(configBase + std::string("Digital_1"));

    createSensors(io(), *objServer, sensors, conn(), changed);
    ASSERT_TRUE(runUntil([&sensors] { return sensors.contains("Digital 3"); }));

    EXPECT_EQ(sensors.size(), 3U);
    EXPECT_TRUE(oldFirst.expired());
    EXPECT_NE(sensors["Digital 1"], nullptr);
    EXPECT_EQ(sensors["Digital 2"], second);
    EXPECT_NE(sensors["Digital 3"], nullptr);
    EXPECT_TRUE(changed->empty());
}

} // namespace
