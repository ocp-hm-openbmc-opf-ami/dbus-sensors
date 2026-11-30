#include "CrashTrace.hpp"
#include "ForkMain.hpp"
#include "QuickExit.hpp"
#include "TestBus.hpp"
#include "Utils.hpp"

#include <systemd/sd-bus.h>

#include <boost/asio/io_context.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/message.hpp>

#include <chrono>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#define main mctpReactorMain
#include "../mctp/MCTPReactorMain.cpp"
#undef main
#pragma GCC diagnostic pop

INSTALL_CRASH_TRACE();
QUICK_EXIT_AFTER_TESTS();

namespace
{

using namespace std::chrono_literals;

void sealForReading(sdbusplus::message_t& msg)
{
    EXPECT_GE(sd_bus_message_seal(msg.get(), 1, 0), 0);
    EXPECT_GE(sd_bus_message_rewind(msg.get(), 1), 0);
}

class ReactorMainTest : public testing::Test
{
  protected:
    void SetUp() override
    {
        conn = test_bus::sharedConnection();
        if (!conn)
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
    }

    sdbusplus::message_t addedSignal(const std::string& path,
                                     const SensorData& config)
    {
        auto msg = conn->new_signal("/xyz/openbmc_project/inventory",
                                    "org.freedesktop.DBus.ObjectManager",
                                    "InterfacesAdded");
        msg.append(sdbusplus::message::object_path(path), config);
        sealForReading(msg);
        return msg;
    }

    sdbusplus::message_t removedSignal(const std::string& path,
                                       const std::set<std::string>& ifaces)
    {
        auto msg = conn->new_signal("/xyz/openbmc_project/inventory",
                                    "org.freedesktop.DBus.ObjectManager",
                                    "InterfacesRemoved");
        msg.append(sdbusplus::message::object_path(path), ifaces);
        sealForReading(msg);
        return msg;
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
};

TEST_F(ReactorMainTest, AssociationServer_AssociateAndDisassociate)
{
    DBusAssociationServer server(conn);
    std::vector<Association> assoc{
        {"chassis", "all_sensors", "/xyz/openbmc_project/inventory/x"}};
    server.associate("/au/com/codeconstruct/mctp1/test", assoc);
    server.associate("/au/com/codeconstruct/mctp1/test", assoc);
    test_bus::runFor(io, 50ms);
    server.disassociate("/au/com/codeconstruct/mctp1/test");
    EXPECT_THROW(server.disassociate("/au/com/codeconstruct/mctp1/test"),
                 std::logic_error);
}

TEST_F(ReactorMainTest, DeviceFromConfig_InvalidAndUnknownConfigs)
{
    EXPECT_FALSE(deviceFromConfig(conn, SensorData{}));

    const std::string i2c = configInterfaceName("MCTPI2CTarget");
    // Missing members violate the schema.
    EXPECT_FALSE(deviceFromConfig(
        conn, SensorData{{i2c, {{"Type", std::string("MCTPI2CTarget")}}}}));
    // Valid members, but no such bus: creation is refused or tolerated.
    deviceFromConfig(conn, SensorData{{i2c,
                                       {{"Type", std::string("MCTPI2CTarget")},
                                        {"Name", std::string("dev")},
                                        {"Address", std::string("29")},
                                        {"Bus", std::string("9")}}}});

    const std::string i3c = configInterfaceName("MCTPI3CTarget");
    EXPECT_FALSE(deviceFromConfig(
        conn, SensorData{{i3c, {{"Type", std::string("MCTPI3CTarget")}}}}));
    deviceFromConfig(conn, SensorData{{i3c,
                                       {{"Type", std::string("MCTPI3CTarget")},
                                        {"Name", std::string("dev3")},
                                        {"Bus", std::string("9")},
                                        {"PID", std::string("0x1234")}}}});
}

TEST_F(ReactorMainTest, InventorySignals_AddedAndRemoved_Tolerated)
{
    DBusAssociationServer server(conn);
    auto reactor = std::make_shared<MCTPReactor>(server);
    const std::string i2c = configInterfaceName("MCTPI2CTarget");

    auto unrelated = addedSignal("/xyz/openbmc_project/inventory/a",
                                 SensorData{{"x.y", {}}});
    addInventory(conn, reactor, unrelated);

    auto bad = addedSignal(
        "/xyz/openbmc_project/inventory/b",
        SensorData{{i2c, {{"Type", std::string("MCTPI2CTarget")}}}});
    addInventory(conn, reactor, bad);

    auto good = addedSignal("/xyz/openbmc_project/inventory/c",
                            SensorData{{i2c,
                                        {{"Type", std::string("MCTPI2CTarget")},
                                         {"Name", std::string("dev")},
                                         {"Address", std::string("29")},
                                         {"Bus", std::string("9")}}}});
    addInventory(conn, reactor, good);

    auto goneOther = removedSignal("/xyz/openbmc_project/inventory/c", {"x.y"});
    removeInventory(reactor, goneOther);
    auto gone = removedSignal("/xyz/openbmc_project/inventory/c", {i2c});
    removeInventory(reactor, gone);
    auto goneUnknown =
        removedSignal("/xyz/openbmc_project/inventory/never", {i2c});
    removeInventory(reactor, goneUnknown);

    ManagedObjectType entities;
    entities[sdbusplus::message::object_path(
        "/xyz/openbmc_project/inventory/d")] =
        SensorData{{i2c, {{"Type", std::string("MCTPI2CTarget")}}}};
    manageMCTPEntity(conn, reactor, entities);
    reactor->tick();
}

// Configurations complete enough to reach device creation and management.
TEST_F(ReactorMainTest, InventorySignals_CompleteDeviceConfigurations_Managed)
{
    DBusAssociationServer server(conn);
    auto reactor = std::make_shared<MCTPReactor>(server);
    const std::string i2c = configInterfaceName("MCTPI2CTarget");
    const std::string i3c = configInterfaceName("MCTPI3CTarget");

    SensorData i2cData{{i2c,
                        {{"Type", std::string("MCTPI2CTarget")},
                         {"Name", std::string("dev2")},
                         {"Address", std::string("29")},
                         {"Bus", std::string("1")}}}};
    SensorData i3cData{{i3c,
                        {{"Type", std::string("MCTPI3CTarget")},
                         {"Name", std::string("dev3")},
                         {"Address", std::vector<uint8_t>{0x1, 0x2, 0x3}},
                         {"Bus", std::string("0")}}}};
    for (const auto& [path, data] :
         {std::pair{"/xyz/openbmc_project/inventory/e", i2cData},
          std::pair{"/xyz/openbmc_project/inventory/f", i3cData}})
    {
        auto added = addedSignal(path, data);
        addInventory(conn, reactor, added);
        // A repeated addition of the same device exercises the state machine.
        auto again = addedSignal(path, data);
        addInventory(conn, reactor, again);
        auto gone = removedSignal(path, {i2c, i3c});
        removeInventory(reactor, gone);
    }
    ManagedObjectType entities;
    entities[sdbusplus::message::object_path(
        "/xyz/openbmc_project/inventory/g")] = i2cData;
    entities[sdbusplus::message::object_path(
        "/xyz/openbmc_project/inventory/h")] = i3cData;
    manageMCTPEntity(conn, reactor, entities);
    reactor->tick();
    test_bus::runFor(io, 100ms);
}

TEST_F(ReactorMainTest, ExitReactor_StopsTheIoContext)
{
    boost::asio::io_context local;
    auto msg = conn->new_signal("/org/freedesktop/DBus", "org.freedesktop.DBus",
                                "NameOwnerChanged");
    msg.append(std::string("au.com.codeconstruct.MCTP1"));
    sealForReading(msg);
    exitReactor(&local, msg);
    EXPECT_TRUE(local.stopped());
}

// The daemon exits cleanly when mctpd (a dependency) loses its bus name.
TEST_F(ReactorMainTest, Main_RunsInChild_ExitsWhenDependencyLost)
{
    test_bus::requestName(*conn, "au.com.codeconstruct.MCTP1");
    auto poke = [&] {
        conn->async_method_call(
            [](const boost::system::error_code&, uint32_t) {},
            "org.freedesktop.DBus", "/org/freedesktop/DBus",
            "org.freedesktop.DBus", "ReleaseName",
            std::string("au.com.codeconstruct.MCTP1"));
    };
    fork_main::run(io, mctpReactorMain, 4000ms, poke);
    SUCCEED();
}

} // namespace
