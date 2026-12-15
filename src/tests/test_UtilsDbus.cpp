#include "DeviceMgmt.hpp"
#include "TestBus.hpp"
#include "Utils.hpp"

#include <boost/asio/executor_work_guard.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/system/error_code.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus.hpp>
#include <sdbusplus/bus/match.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

// Defined in Utils.cpp with external linkage but not declared in a header.
void setInventoryAssociation(
    const std::weak_ptr<sdbusplus::asio::dbus_interface>& weakRef,
    const std::string& inventoryPath, const std::string& chassisPath);

namespace
{

using namespace std::chrono_literals;

using Associations =
    std::vector<std::tuple<std::string, std::string, std::string>>;

constexpr const char* specialModePath =
    "/xyz/openbmc_project/security/special_mode";
constexpr const char* specialModeIface =
    "xyz.openbmc_project.Security.SpecialMode";
constexpr const char* modeManufacturing =
    "xyz.openbmc_project.Control.Security.SpecialMode.Modes.Manufacturing";
constexpr const char* modeNone =
    "xyz.openbmc_project.Control.Security.SpecialMode.Modes.None";
constexpr const char* hostRunning =
    "xyz.openbmc_project.State.Host.HostState.Running";
constexpr const char* hostOff = "xyz.openbmc_project.State.Host.HostState.Off";
constexpr const char* chassisOn =
    "xyz.openbmc_project.State.Chassis.PowerState.On";
constexpr const char* chassisOff =
    "xyz.openbmc_project.State.Chassis.PowerState.Off";
constexpr const char* osStandby =
    "xyz.openbmc_project.State.OperatingSystem.Status.OSStatus.Standby";
constexpr const char* osInactive =
    "xyz.openbmc_project.State.OperatingSystem.Status.OSStatus.Inactive";
constexpr const char* boardPath =
    "/xyz/openbmc_project/inventory/system/board/B1";

// One io_context/connection for the whole binary. Utils.cpp keeps
// file-static matches and function-static timers bound to the first
// connection passed in, so these are intentionally leaked to stay valid until
// process exit.
class UtilsDbusTest : public testing::Test
{
  protected:
    static void SetUpTestSuite()
    {
        if (io != nullptr)
        {
            return;
        }
        io = &test_bus::sharedIo();
        // NOLINTBEGIN(cppcoreguidelines-owning-memory)
        conn = new std::shared_ptr<sdbusplus::asio::connection>(
            test_bus::sharedConnection());
        if (*conn)
        {
            server = new sdbusplus::asio::object_server(*conn);
        }
        // NOLINTEND(cppcoreguidelines-owning-memory)
    }

    void SetUp() override
    {
        if (!*conn)
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
    }

    static std::shared_ptr<sdbusplus::asio::connection>& bus()
    {
        return *conn;
    }

    static bool runUntil(const std::function<bool()>& pred,
                         std::chrono::milliseconds timeout = 5s)
    {
        return test_bus::runUntil(*io, pred, timeout);
    }

    template <typename T>
    static std::shared_ptr<sdbusplus::asio::dbus_interface> addIface(
        const std::string& path, const std::string& name,
        const std::string& prop, const T& value)
    {
        auto iface = server->add_interface(path, name);
        iface->register_property(prop, value);
        iface->initialize();
        return iface;
    }

    // Registers a fake ObjectMapper once for the remainder of the binary.
    static void ensureMapper()
    {
        static bool registered = false;
        if (registered)
        {
            return;
        }
        registered = true;
        test_bus::requestName(*bus(), mapper::busName);
        auto mapperIface =
            server->add_interface(mapper::path, mapper::interface);
        mapperIface->register_method(
            mapper::subtree,
            [](const std::string& path, int32_t,
               const std::vector<std::string>&) -> GetSubTreeType {
                const std::string owner = bus()->get_unique_name();
                if (path == "/xyz/openbmc_project/inventory/system")
                {
                    return {
                        {"/xyz/openbmc_project/inventory/system/chassis",
                         {{owner,
                           {"xyz.openbmc_project.Inventory.Item.Chassis"}}}},
                        {"/xyz/openbmc_project/inventory/system",
                         {{owner,
                           {"xyz.openbmc_project.Inventory.Item.System"}}}}};
                }
                return {{boardPath,
                         {{owner,
                           {"xyz.openbmc_project.Configuration.TestType",
                            "xyz.openbmc_project.Configuration.TestType."
                            "Thresholds0",
                            "xyz.openbmc_project.Other"}}}},
                        {"/xyz/openbmc_project/inventory/empty", {}}};
            });
        mapperIface->initialize();

        // Configuration objects served by the same connection.
        addIface(boardPath, "xyz.openbmc_project.Configuration.TestType",
                 "Name", std::string("B1"));
        addIface(boardPath,
                 "xyz.openbmc_project.Configuration.TestType.Thresholds0",
                 "Severity", 0.0);
    }

    static Associations getAssociations(const std::string& path)
    {
        Associations result;
        bool done = false;
        bus()->async_method_call(
            [&result, &done](const boost::system::error_code& ec,
                             const std::variant<Associations>& value) {
                if (!ec)
                {
                    result = std::get<Associations>(value);
                }
                done = true;
            },
            bus()->get_unique_name(), path, "org.freedesktop.DBus.Properties",
            "Get", association::interface, "Associations");
        runUntil([&done] { return done; });
        return result;
    }

    static boost::asio::io_context* io;
    static std::shared_ptr<sdbusplus::asio::connection>* conn;
    static sdbusplus::asio::object_server* server;
};

boost::asio::io_context* UtilsDbusTest::io = nullptr;
std::shared_ptr<sdbusplus::asio::connection>* UtilsDbusTest::conn = nullptr;
sdbusplus::asio::object_server* UtilsDbusTest::server = nullptr;

// ---------------------------------------------------------------------------
// Services absent (must run before ensureMapper())
// ---------------------------------------------------------------------------

TEST_F(UtilsDbusTest, GetConfiguration_NoMapper_CallbackWithEmptyResult)
{
    bool called = false;
    size_t size = 1;
    {
        auto getter = std::make_shared<GetSensorConfiguration>(
            bus(), [&called, &size](ManagedObjectType& resp) {
                called = true;
                size = resp.size();
            });
        getter->getConfiguration({"TestType"});
    }
    EXPECT_TRUE(runUntil([&called] { return called; }));
    EXPECT_EQ(size, 0U);
}

TEST_F(UtilsDbusTest, GetPath_NoOwnerNoRetries_CallbackWithEmptyResult)
{
    bool called = false;
    {
        auto getter = std::make_shared<GetSensorConfiguration>(
            bus(), [&called](ManagedObjectType&) { called = true; });
        getter->getPath("/a", "xyz.openbmc_project.Configuration.T",
                        "org.example.Absent", 0);
    }
    EXPECT_TRUE(runUntil([&called] { return called; }));
}

TEST_F(UtilsDbusTest, CreateInventoryAssoc_NoMapper_DefaultAssociations)
{
    const std::string sensorPath = "/xyz/openbmc_project/inventory/x/sensor1";
    auto iface =
        server->add_interface("/test/assoc/nomapper", association::interface);

    createInventoryAssoc(bus(), iface, sensorPath);

    Associations expected{
        {"inventory", "sensors", "/xyz/openbmc_project/inventory/x"},
        {"chassis", "all_sensors", "/xyz/openbmc_project/inventory/x"}};
    EXPECT_TRUE(runUntil([&] {
        return getAssociations("/test/assoc/nomapper") == expected;
    }));
}

TEST_F(UtilsDbusTest, GetSensorConfigurationSync_NoEntityManager_False)
{
    ManagedObjectType resp;
    EXPECT_FALSE(getSensorConfiguration("TestType", bus(), resp, false));
    EXPECT_TRUE(resp.empty());
}

TEST_F(UtilsDbusTest, GetSensorConfiguration_RetriesExhausted_Callback)
{
    // One retry each: the mapper and owner stay absent, so after the 10 s
    // retry timer both lookups fail again and give up.
    bool called = false;
    {
        auto getter = std::make_shared<GetSensorConfiguration>(
            bus(), [&called](ManagedObjectType&) { called = true; });
        getter->getConfiguration({"TestType"}, 1);
        getter->getPath("/a", "xyz.openbmc_project.Configuration.T",
                        "org.example.Absent", 1);
    }
    EXPECT_TRUE(runUntil([&called] { return called; }, 15s));
}

TEST_F(UtilsDbusTest, SetLed_NoLedManager_ErrorLogged)
{
    // The LED group manager is absent; the failure is only logged.
    EXPECT_NO_THROW(setLed(bus(), "enclosure_identify", true));
    test_bus::runFor(*io, 200ms);
}

// ---------------------------------------------------------------------------
// Power, post and chassis state matches
// ---------------------------------------------------------------------------

TEST_F(UtilsDbusTest, PowerMatch_StateChanges_TrackedAndCallbacksInvoked)
{
    test_bus::requestName(*bus(), power::busname);
    test_bus::requestName(*bus(), chassis::busname);
    auto host = server->add_interface(power::path, power::interface);
    host->register_property(power::property, std::string(hostRunning));
    host->register_property("Other", std::string("x"));
    host->initialize();
    auto post = addIface(post::path, post::interface, post::property,
                         std::string(osStandby));
    auto chassisIface = addIface(chassis::path, chassis::interface,
                                 chassis::property, std::string(chassisOn));
    // The callback is kept by file-static matches for the rest of the
    // binary, so it must not capture test-local state.
    static std::vector<std::pair<PowerState, bool>> events;

    setupPowerMatchCallback(bus(), [](PowerState type, bool state) {
        events.emplace_back(type, state);
    });
    setupPowerMatch(bus()); // second call is a no-op

    // Initial state is read with Properties.Get.
    ASSERT_TRUE(
        runUntil([] { return isPowerOn() && hasBiosPost() && isChassisOn(); }));
    EXPECT_TRUE(readingStateGood(PowerState::on));
    EXPECT_TRUE(readingStateGood(PowerState::biosPost));
    EXPECT_TRUE(readingStateGood(PowerState::chassisOn));

    // Off transitions are applied immediately.
    host->set_property("Other", std::string("y")); // ignored property
    host->set_property(power::property, std::string(hostOff));
    post->set_property(post::property, std::string(osInactive));
    chassisIface->set_property(chassis::property, std::string(chassisOff));
    ASSERT_TRUE(runUntil([] {
        return !isPowerOn() && !hasBiosPost() && !isChassisOn();
    }));
    EXPECT_FALSE(readingStateGood(PowerState::on));
    EXPECT_FALSE(readingStateGood(PowerState::biosPost));
    EXPECT_FALSE(readingStateGood(PowerState::chassisOn));

    // A quick on/off cancels the pending power-on delay.
    host->set_property(power::property, std::string(hostRunning));
    chassisIface->set_property(chassis::property, std::string(chassisOn));
    test_bus::runFor(*io, 200ms);
    host->set_property(power::property, std::string(hostOff));
    chassisIface->set_property(chassis::property, std::string(chassisOff));
    test_bus::runFor(*io, 200ms);
    EXPECT_FALSE(isPowerOn());
    EXPECT_FALSE(isChassisOn());

    // On transitions are applied after a 10 second delay.
    host->set_property(power::property, std::string(hostRunning));
    chassisIface->set_property(chassis::property, std::string(chassisOn));
    post->set_property(post::property, std::string(osStandby));
    EXPECT_TRUE(runUntil([] { return isPowerOn() && isChassisOn(); }, 12s));
    EXPECT_TRUE(hasBiosPost());
    EXPECT_FALSE(events.empty());
}

// ---------------------------------------------------------------------------
// Manufacturing (special) mode
// ---------------------------------------------------------------------------

TEST_F(UtilsDbusTest, ManufacturingMode_GetChangedAndAdded_Tracked)
{
    test_bus::requestName(*bus(), "xyz.openbmc_project.SpecialMode");
    auto mode = server->add_interface(specialModePath, specialModeIface);
    mode->register_property("SpecialMode", std::string(modeManufacturing));
    mode->register_property("Other", std::string("x"));
    mode->initialize();

    setupManufacturingModeMatch(*bus());
    ASSERT_TRUE(runUntil([] { return getManufacturingMode(); }));

    // PropertiesChanged without SpecialMode is ignored.
    mode->set_property("Other", std::string("y"));
    mode->set_property("SpecialMode", std::string(modeNone));
    ASSERT_TRUE(runUntil([] { return !getManufacturingMode(); }));

    // InterfacesAdded for an unrelated interface is ignored.
    auto unrelated = addIface(specialModePath, "xyz.openbmc_project.Unrelated",
                              "Name", std::string("u"));
    // InterfacesAdded for SpecialMode without the property is ignored.
    server->remove_interface(mode);
    mode.reset();
    auto noProp =
        addIface(specialModePath, specialModeIface, "Other", std::string("z"));
    test_bus::runFor(*io, 200ms);
    EXPECT_FALSE(getManufacturingMode());

    // InterfacesAdded with SpecialMode=Manufacturing enables the mode.
    server->remove_interface(noProp);
    noProp.reset();
    auto added = addIface(specialModePath, specialModeIface, "SpecialMode",
                          std::string(modeManufacturing));
    EXPECT_TRUE(runUntil([] { return getManufacturingMode(); }));

    // Restore normal mode for any later tests.
    added->set_property("SpecialMode", std::string(modeNone));
    EXPECT_TRUE(runUntil([] { return !getManufacturingMode(); }));
}

// ---------------------------------------------------------------------------
// Configuration discovery and associations with a fake ObjectMapper
// ---------------------------------------------------------------------------

TEST_F(UtilsDbusTest, GetConfiguration_FakeMapper_CollectsMatchingInterfaces)
{
    ensureMapper();
    bool called = false;
    ManagedObjectType result;
    {
        auto getter = std::make_shared<GetSensorConfiguration>(
            bus(), [&called, &result](ManagedObjectType& resp) {
                called = true;
                result = resp;
            });
        getter->getConfiguration({"TestType"}, 9); // retries clamp to 5
    }

    ASSERT_TRUE(runUntil([&called] { return called; }));
    ASSERT_EQ(result.size(), 1U);
    const auto& ifaces = result.begin()->second;
    EXPECT_TRUE(ifaces.contains("xyz.openbmc_project.Configuration.TestType"));
    EXPECT_TRUE(ifaces.contains(
        "xyz.openbmc_project.Configuration.TestType.Thresholds0"));
    EXPECT_FALSE(ifaces.contains("xyz.openbmc_project.Other"));
}

TEST_F(UtilsDbusTest, CreateInventoryAssoc_FakeMapper_SystemChassisUsed)
{
    ensureMapper();
    const std::string sensorPath =
        "/xyz/openbmc_project/inventory/system/board/B1/sensor";
    auto iface =
        server->add_interface("/test/assoc/mapper", association::interface);

    createInventoryAssoc(bus(), iface, sensorPath);

    Associations expected{
        {"inventory", "sensors", boardPath},
        {"chassis", "all_sensors", "/xyz/openbmc_project/inventory/system"}};
    EXPECT_TRUE(runUntil([&] {
        return getAssociations("/test/assoc/mapper") == expected;
    }));
}

TEST_F(UtilsDbusTest, CreateAssociation_RealInterface_ParentChassis)
{
    auto iface =
        server->add_interface("/test/assoc/create", association::interface);

    createAssociation(iface, "/xyz/openbmc_project/inventory/system/b/c");

    Associations expected{
        {"chassis", "all_sensors", "/xyz/openbmc_project/inventory/system/b"}};
    EXPECT_EQ(getAssociations("/test/assoc/create"), expected);
}

TEST_F(UtilsDbusTest, SetInventoryAssociation_LiveInterface_Registers)
{
    auto iface =
        server->add_interface("/test/assoc/set", association::interface);

    setInventoryAssociation(iface, "/inv/a", "/inv/chassis");

    Associations expected{{"inventory", "sensors", "/inv/a"},
                          {"chassis", "all_sensors", "/inv/chassis"}};
    EXPECT_EQ(getAssociations("/test/assoc/set"), expected);
}

// ---------------------------------------------------------------------------
// Synchronous GetManagedObjects against a fake EntityManager on its own thread
// ---------------------------------------------------------------------------

TEST_F(UtilsDbusTest, GetSensorConfigurationSync_FakeEntityManager_Filters)
{
    std::promise<bool> ready;
    auto readyFuture = ready.get_future();
    boost::asio::io_context emIo;
    std::thread emThread([&ready, &emIo] {
        auto emConn = test_bus::connect(emIo);
        if (!emConn)
        {
            ready.set_value(false);
            return;
        }
        test_bus::requestName(*emConn, entityManagerName);
        sdbusplus::asio::object_server emServer(emConn, true);
        emServer.add_manager("/xyz/openbmc_project/inventory");
        auto a = emServer.add_interface(
            "/xyz/openbmc_project/inventory/system/board/B2",
            "xyz.openbmc_project.Configuration.TestType");
        a->register_property("Name", std::string("B2"));
        a->initialize();
        auto b = emServer.add_interface(
            "/xyz/openbmc_project/inventory/system/board/B3",
            "xyz.openbmc_project.Configuration.Other");
        b->register_property("Name", std::string("B3"));
        b->initialize();
        ready.set_value(true);
        auto guard = boost::asio::make_work_guard(emIo);
        emIo.run();
    });

    if (readyFuture.get())
    {
        ManagedObjectType typeResp;
        ManagedObjectType otherResp;
        EXPECT_TRUE(getSensorConfiguration("TestType", bus(), typeResp, false));
        // Second lookup is served from the cache.
        EXPECT_TRUE(getSensorConfiguration("Other", bus(), otherResp, true));
        EXPECT_EQ(typeResp.size(), 1U);
        EXPECT_EQ(otherResp.size(), 1U);
    }

    emIo.stop();
    emThread.join();
}

// ---------------------------------------------------------------------------
// PropertiesChanged matches for configuration types
// ---------------------------------------------------------------------------

TEST_F(UtilsDbusTest, PropertiesChangedMatches_ConfigChange_HandlerCalled)
{
    const I2CDeviceTypeMap types = {{"TMP75", I2CDeviceType{"tmp75", true}},
                                    {"LM75A", I2CDeviceType{"lm75a", true}}};
    int calls = 0;
    auto matches = setupPropertiesChangedMatches(
        *bus(), types, [&calls](sdbusplus::message_t&) { ++calls; });
    ASSERT_EQ(matches.size(), 2U);

    auto cfg = addIface("/xyz/openbmc_project/inventory/system/board/PC",
                        "xyz.openbmc_project.Configuration.TMP75", "Name",
                        std::string("a"));
    cfg->set_property("Name", std::string("b"));

    EXPECT_TRUE(runUntil([&calls] { return calls > 0; }));
}

} // namespace
