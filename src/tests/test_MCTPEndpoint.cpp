#include "MCTPEndpoint.hpp"
#include "TestBus.hpp"
#include "Utils.hpp"

#include <systemd/sd-bus.h>

#include <boost/asio/io_context.hpp>
#include <boost/asio/post.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus.hpp>
#include <sdbusplus/server/interface.hpp>
#include <sdbusplus/vtable.hpp>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <system_error>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

TEST(I2CMCTPDDevice, matchEmptyConfig)
{
    SensorData config{};
    EXPECT_FALSE(I2CMCTPDDevice::match(config));
}

TEST(I2CMCTPDDevice, matchIrrelevantConfig)
{
    SensorData config{{"xyz.openbmc_project.Configuration.NVME1000", {}}};
    EXPECT_FALSE(I2CMCTPDDevice::match(config));
}

TEST(I2CMCTPDDevice, matchRelevantConfig)
{
    SensorData config{{"xyz.openbmc_project.Configuration.MCTPI2CTarget", {}}};
    EXPECT_TRUE(I2CMCTPDDevice::match(config));
}

TEST(I2CMCTPDDevice, fromBadIfaceNoType)
{
    SensorBaseConfigMap iface{{}};
    EXPECT_THROW(I2CMCTPDDevice::from({}, iface), std::invalid_argument);
}

TEST(I2CMCTPDDevice, fromBadIfaceWrongType)
{
    SensorBaseConfigMap iface{{"Type", "NVME1000"}};
    EXPECT_THROW(I2CMCTPDDevice::from({}, iface), std::invalid_argument);
}

TEST(I2CMCTPDDevice, fromBadIfaceNoAddress)
{
    SensorBaseConfigMap iface{
        {"Bus", "0"},
        {"Name", "test"},
        {"Type", "MCTPI2CTarget"},
    };
    EXPECT_THROW(I2CMCTPDDevice::from({}, iface), std::invalid_argument);
}

TEST(I2CMCTPDDevice, fromBadIfaceBadAddress)
{
    SensorBaseConfigMap iface{
        {"Address", "not a number"},
        {"Bus", "0"},
        {"Name", "test"},
        {"Type", "MCTPI2CTarget"},
    };
    EXPECT_THROW(I2CMCTPDDevice::from({}, iface), std::invalid_argument);
}

TEST(I2CMCTPDDevice, fromBadIfaceNoBus)
{
    SensorBaseConfigMap iface{
        {"Address", "0x1d"},
        {"Name", "test"},
        {"Type", "MCTPI2CTarget"},
    };
    EXPECT_THROW(I2CMCTPDDevice::from({}, iface), std::invalid_argument);
}

TEST(I2CMCTPDDevice, fromBadIfaceBadBus)
{
    SensorBaseConfigMap iface{
        {"Address", "0x1d"},
        {"Bus", "not a number"},
        {"Name", "test"},
        {"Type", "MCTPI2CTarget"},
    };
    EXPECT_THROW(I2CMCTPDDevice::from({}, iface), std::invalid_argument);
}

TEST(I2CMCTPDDevice, fromBadIfaceNoName)
{
    SensorBaseConfigMap iface{
        {"Address", "0x1d"},
        {"Bus", "0"},
        {"Type", "MCTPI2CTarget"},
    };
    EXPECT_THROW(I2CMCTPDDevice::from({}, iface), std::invalid_argument);
}

namespace
{

using namespace std::chrono_literals;

constexpr const char* mctpdBusName = "au.com.codeconstruct.MCTP1";
constexpr const char* busOwnerIface = "au.com.codeconstruct.MCTP.BusOwner1";
constexpr const char* endpointIface = "au.com.codeconstruct.MCTP.Endpoint1";
constexpr const char* endpointPath =
    "/au/com/codeconstruct/mctp1/networks/1/endpoints/9";

// ---------------------------------------------------------------------------
// Pure helpers
// ---------------------------------------------------------------------------

TEST(MCTPException, What_ReturnsDescription)
{
    MCTPException ex("broken");
    EXPECT_STREQ(ex.what(), "broken");
}

TEST(MCTPInterface, Comparison_UsesNameAndTransport)
{
    MCTPInterface a{"mctpi2c1", MCTPTransport::SMBus};
    MCTPInterface b{"mctpi2c1", MCTPTransport::SMBus};
    MCTPInterface c{"mctpi2c2", MCTPTransport::SMBus};
    MCTPInterface reserved{"mctpi2c1", MCTPTransport::Reserved};
    EXPECT_TRUE(a == b);
    EXPECT_TRUE(a < c);
    // Same name: ordered by transport.
    EXPECT_TRUE(reserved < a);
    EXPECT_FALSE(a == reserved);
}

TEST(MCTPDDevice, DeleteThroughBasePointer_Destroyed)
{
    std::unique_ptr<MCTPDevice> dev = std::make_unique<MCTPDDevice>(
        nullptr, "mctpi2c1", std::vector<uint8_t>{0x1d});
    std::unique_ptr<MCTPEndpoint> ep = std::make_unique<MCTPDEndpoint>(
        nullptr, nullptr, std::string(endpointPath), 1, 9);
    EXPECT_EQ(ep->eid(), 9);
    EXPECT_NO_THROW(ep.reset());
    EXPECT_NO_THROW(dev.reset());
}

TEST(MCTPDDevice, Describe_PhysicalAddressFormatting)
{
    auto none = std::make_shared<MCTPDDevice>(nullptr, "mctpi2c1",
                                              std::vector<uint8_t>{});
    auto one = std::make_shared<MCTPDDevice>(nullptr, "mctpi2c1",
                                             std::vector<uint8_t>{0x1d});
    auto many = std::make_shared<MCTPDDevice>(
        nullptr, "mctpi3c0", std::vector<uint8_t>{0x01, 0xab, 0x0f});

    EXPECT_EQ(none->describe(), "interface: mctpi2c1");
    EXPECT_EQ(one->describe(), "interface: mctpi2c1, address: 0x [ 1d ]");
    EXPECT_EQ(many->describe(),
              "interface: mctpi3c0, address: 0x [ 01 ab 0f ]");
}

TEST(MCTPDDevice, Id_StableAndDistinct)
{
    MCTPDDevice a(nullptr, "mctpi2c1", {0x1d});
    MCTPDDevice b(nullptr, "mctpi2c1", {0x1d});
    MCTPDDevice c(nullptr, "mctpi2c1", {0x1e});
    MCTPDDevice d(nullptr, "mctpi2c2", {0x1d});

    EXPECT_EQ(a.id(), b.id());
    EXPECT_NE(a.id(), c.id());
    EXPECT_NE(a.id(), d.id());
}

TEST(MCTPDDevice, Remove_NoEndpoint_NoOp)
{
    auto dev = std::make_shared<MCTPDDevice>(nullptr, "mctpi2c1",
                                             std::vector<uint8_t>{0x1d});
    EXPECT_NO_THROW(dev->remove());
}

TEST(MCTPDEndpoint, Accessors_ReturnConstructionValues)
{
    auto dev = std::make_shared<MCTPDDevice>(nullptr, "mctpi2c1",
                                             std::vector<uint8_t>{0x1d});
    auto ep = std::make_shared<MCTPDEndpoint>(dev, nullptr,
                                              std::string(endpointPath), 1, 9);

    EXPECT_EQ(ep->network(), 1);
    EXPECT_EQ(ep->eid(), 9);
    EXPECT_EQ(ep->device(), dev);
    EXPECT_EQ(MCTPDEndpoint::path(ep), endpointPath);
    EXPECT_EQ(ep->describe(),
              "network: 1, EID: 9 | interface: mctpi2c1, address: 0x [ 1d ]");
    EXPECT_NO_THROW(ep->removed()); // no subscription
}

TEST(I2CMCTPDDevice, MatchInterfaceSet)
{
    EXPECT_TRUE(I2CMCTPDDevice::match(std::set<std::string>{
        "xyz.openbmc_project.Configuration.MCTPI2CTarget"}));
    EXPECT_FALSE(I2CMCTPDDevice::match(std::set<std::string>{}));
}

TEST(I2CMCTPDDevice, FromValidConfigNoNetDevice_ReturnsNull)
{
    // No MCTP net device exists for the bus in the test environment.
    SensorBaseConfigMap iface{
        {"Address", "29"},
        {"Bus", "9999"},
        {"Name", "dev"},
        {"Type", "MCTPI2CTarget"},
    };
    EXPECT_EQ(I2CMCTPDDevice::from({}, iface), nullptr);
}

TEST(I2CMCTPDDevice, FromHexAddress_PartiallyParsed)
{
    // from_chars stops at 'x' and the remainder is ignored (finding #11).
    SensorBaseConfigMap iface{
        {"Address", "0x1d"},
        {"Bus", "9999"},
        {"Name", "dev"},
        {"Type", "MCTPI2CTarget"},
    };
    EXPECT_NO_THROW(I2CMCTPDDevice::from({}, iface));
}

TEST(I3CMCTPDDevice, Match_ConfigAndInterfaceSet)
{
    SensorData relevant{
        {"xyz.openbmc_project.Configuration.MCTPI3CTarget", {}}};
    SensorData irrelevant{{"xyz.openbmc_project.Configuration.X", {}}};

    EXPECT_TRUE(I3CMCTPDDevice::match(relevant));
    EXPECT_FALSE(I3CMCTPDDevice::match(irrelevant));
    EXPECT_TRUE(I3CMCTPDDevice::match(std::set<std::string>{
        "xyz.openbmc_project.Configuration.MCTPI3CTarget"}));
    EXPECT_FALSE(I3CMCTPDDevice::match(std::set<std::string>{"x"}));
}

SensorBaseConfigMap i3cConfig()
{
    return {
        {"Address", std::vector<uint64_t>{0x02, 0x24, 0x00, 0x00, 0x00, 0x01}},
        {"Bus", "9999"},
        {"Name", "dev"},
        {"Type", "MCTPI3CTarget"},
    };
}

TEST(I3CMCTPDDevice, FromBadConfigs_Throw)
{
    SensorBaseConfigMap noType{{"Bus", "1"}};
    SensorBaseConfigMap wrongType{{"Type", "MCTPI2CTarget"}};
    auto noAddress = i3cConfig();
    noAddress.erase("Address");
    auto noBus = i3cConfig();
    noBus.erase("Bus");
    auto noName = i3cConfig();
    noName.erase("Name");
    auto emptyAddress = i3cConfig();
    emptyAddress["Address"] = std::vector<uint64_t>{};
    auto badBus = i3cConfig();
    badBus["Bus"] = "x1";
    auto stringAddress = i3cConfig();
    stringAddress["Address"] = "0x1d";

    for (const auto& cfg : {noType, wrongType, noAddress, noBus, noName,
                            emptyAddress, badBus, stringAddress})
    {
        EXPECT_THROW(I3CMCTPDDevice::from({}, cfg), std::invalid_argument);
    }
}

TEST(I3CMCTPDDevice, FromValidConfigNoNetDevice_ReturnsNull)
{
    EXPECT_EQ(I3CMCTPDDevice::from({}, i3cConfig()), nullptr);
}

// ---------------------------------------------------------------------------
// MCTPDDevice / MCTPDEndpoint against a fake mctpd on the private test bus
// ---------------------------------------------------------------------------

class FakeMctpdTest : public testing::Test
{
  protected:
    void SetUp() override
    {
        conn = test_bus::sharedConnection();
        if (!conn)
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        test_bus::requestName(*conn, mctpdBusName);
        server = std::make_unique<sdbusplus::asio::object_server>(conn);

        // mctpd replies to AssignEndpoint with four flat values ("yisb").
        // sdbusplus::asio would append a returned std::tuple as a single
        // struct, so the method is registered with a raw vtable instead.
        busOwner.emplace(static_cast<sdbusplus::bus_t&>(*conn),
                         "/au/com/codeconstruct/mctp1/interfaces/mctpi2c1",
                         busOwnerIface, busOwnerVtable.data(), this);
    }

    void TearDown() override
    {
        // Drain replies and signals for this test while its state is alive.
        test_bus::runFor(io, 50ms);
        busOwner.reset();
        dropEndpointObject();
    }

    static int assignEndpoint(sd_bus_message* msg, void* userdata,
                              sd_bus_error* /*error*/)
    {
        auto* self = static_cast<FakeMctpdTest*>(userdata);
        const void* data = nullptr;
        size_t size = 0;
        int r = sd_bus_message_read_array(msg, 'y', &data, &size);
        if (r < 0)
        {
            return r;
        }
        const auto* bytes = static_cast<const uint8_t*>(data);
        // NOLINTNEXTLINE(cppcoreguidelines-pro-bounds-pointer-arithmetic)
        self->lastPhysaddr.assign(bytes, bytes + size);
        self->addEndpointObject();
        // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg)
        return sd_bus_reply_method_return(msg, "yisb", 9, 1, endpointPath, 1);
    }

    static constexpr std::array<sdbusplus::vtable::vtable_t, 3> busOwnerVtable =
        {sdbusplus::vtable::start(),
         sdbusplus::vtable::method("AssignEndpoint", "ay", "yisb",
                                   assignEndpoint),
         sdbusplus::vtable::end()};

    void addEndpointObject()
    {
        if (endpoint)
        {
            return;
        }
        endpoint = server->add_interface(endpointPath, endpointIface);
        endpoint->register_property("Connectivity", std::string("Available"));
        endpoint->register_property("Other", std::string("x"));
        endpoint->register_method("Remove", [this]() {
            ++removeCalls;
            // Defer: the interface must not be destroyed from inside its
            // own method handler.
            boost::asio::post(io, [this]() { dropEndpointObject(); });
        });
        endpoint->initialize();
    }

    void dropEndpointObject()
    {
        if (endpoint)
        {
            server->remove_interface(endpoint);
            endpoint.reset();
        }
    }

    std::shared_ptr<MCTPEndpoint> setupDevice(
        const std::shared_ptr<MCTPDDevice>& dev, std::error_code& ec)
    {
        std::shared_ptr<MCTPEndpoint> result;
        bool done = false;
        dev->setup([&](const std::error_code& e,
                       const std::shared_ptr<MCTPEndpoint>& ep) {
            ec = e;
            result = ep;
            done = true;
        });
        EXPECT_TRUE(test_bus::runUntil(io, [&done] { return done; }));
        return result;
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    std::unique_ptr<sdbusplus::asio::object_server> server;
    std::optional<sdbusplus::server::interface_t> busOwner;
    std::shared_ptr<sdbusplus::asio::dbus_interface> endpoint;
    std::vector<uint8_t> lastPhysaddr;
    int removeCalls = 0;
};

TEST_F(FakeMctpdTest, Setup_AssignsEndpoint_EventsDelivered)
{
    auto dev = std::make_shared<MCTPDDevice>(conn, "mctpi2c1",
                                             std::vector<uint8_t>{0x1d});
    std::error_code ec;
    auto ep = setupDevice(dev, ec);

    ASSERT_FALSE(ec);
    ASSERT_NE(ep, nullptr);
    EXPECT_EQ(lastPhysaddr, std::vector<uint8_t>{0x1d});
    EXPECT_EQ(ep->eid(), 9);
    EXPECT_EQ(ep->network(), 1);

    int available = 0;
    int degraded = 0;
    int removed = 0;
    ep->subscribe([&degraded](const auto&) { ++degraded; },
                  [&available](const auto&) { ++available; },
                  [&removed](const auto&) { ++removed; });

    // Initial state comes from Properties.Get.
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return available == 1; }));

    endpoint->set_property("Other", std::string("y")); // ignored
    endpoint->set_property("Connectivity", std::string("Degraded"));
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return degraded == 1; }));
    endpoint->set_property("Connectivity", std::string("Unknown"));
    endpoint->set_property("Connectivity", std::string("Available"));
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return available == 2; }));

    // An unrelated interface removed from the endpoint path is ignored.
    auto extra = server->add_interface(endpointPath, "x.Unrelated");
    extra->register_property("A", std::string("a"));
    extra->initialize();
    server->remove_interface(extra);
    extra.reset();
    test_bus::runFor(io, 100ms);
    EXPECT_EQ(removed, 0);

    // Removing the device asks mctpd to remove the endpoint, whose
    // InterfacesRemoved signal notifies the subscriber.
    dev->remove();
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return removed == 1; }));
    EXPECT_EQ(removeCalls, 1);

    // Removing again is a no-op for the device; a direct endpoint remove
    // fails because the object is gone.
    dev->remove();
    ep->remove();
    test_bus::runFor(io, 100ms);
    EXPECT_EQ(removeCalls, 1);
}

TEST_F(FakeMctpdTest, Setup_UnknownInterface_ReportsError)
{
    auto dev = std::make_shared<MCTPDDevice>(conn, "mctpi2c99",
                                             std::vector<uint8_t>{0x1d});
    std::error_code ec;
    auto ep = setupDevice(dev, ec);

    EXPECT_TRUE(ec);
    EXPECT_EQ(ep, nullptr);
}

TEST_F(FakeMctpdTest, Setup_DeviceDestroyedBeforeReply_CallbackDropped)
{
    bool called = false;
    {
        auto dev = std::make_shared<MCTPDDevice>(conn, "mctpi2c1",
                                                 std::vector<uint8_t>{0x1d});
        dev->setup(
            [&called](const std::error_code&,
                      const std::shared_ptr<MCTPEndpoint>&) { called = true; });
    }
    test_bus::runFor(io, 200ms);
    EXPECT_FALSE(called);
}

TEST_F(FakeMctpdTest, Subscribe_NoEndpointObject_StateQueryFails)
{
    auto dev = std::make_shared<MCTPDDevice>(conn, "mctpi2c1",
                                             std::vector<uint8_t>{0x1d});
    auto ep = std::make_shared<MCTPDEndpoint>(
        dev, conn,
        std::string("/au/com/codeconstruct/mctp1/networks/1/endpoints/77"), 1,
        77);
    int events = 0;

    ep->subscribe([&events](const auto&) { ++events; },
                  [&events](const auto&) { ++events; },
                  [&events](const auto&) { ++events; });
    test_bus::runFor(io, 200ms);

    EXPECT_EQ(events, 0);
}

TEST_F(FakeMctpdTest, Subscribe_InvalidMatchRule_ThrowsMCTPException)
{
    // A quote in the object path makes the connectivity match rule
    // malformed, so registering the match fails.
    auto dev = std::make_shared<MCTPDDevice>(conn, "mctpi2c1",
                                             std::vector<uint8_t>{0x1d});
    auto ep = std::make_shared<MCTPDEndpoint>(
        dev, conn, std::string("/au/com/codeconstruct/bad'path"), 1, 9);
    int events = 0;

    EXPECT_THROW(ep->subscribe([&events](const auto&) { ++events; },
                               [&events](const auto&) { ++events; },
                               [&events](const auto&) { ++events; }),
                 MCTPException);
    // The callbacks were cleared, so removal no longer notifies.
    ep->removed();
    EXPECT_EQ(events, 0);
}

TEST_F(FakeMctpdTest, Subscribe_EndpointDestroyedBeforeReply_Ignored)
{
    addEndpointObject();
    auto dev = std::make_shared<MCTPDDevice>(conn, "mctpi2c1",
                                             std::vector<uint8_t>{0x1d});
    int events = 0;
    {
        auto ep = std::make_shared<MCTPDEndpoint>(
            dev, conn, std::string(endpointPath), 1, 9);
        ep->subscribe([&events](const auto&) { ++events; },
                      [&events](const auto&) { ++events; },
                      [&events](const auto&) { ++events; });
    }
    test_bus::runFor(io, 200ms);
    EXPECT_EQ(events, 0);
}

} // namespace
