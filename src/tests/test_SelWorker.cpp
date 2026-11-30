#include "QuickExit.hpp"
#include "TestBus.hpp"
#include "Utils.hpp"

#include <boost/asio/io_context.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/exception.hpp>

#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>

QUICK_EXIT_AFTER_TESTS();

namespace
{

using namespace std::chrono_literals;

struct NamedError : sdbusplus::exception_t
{
    explicit NamedError(const char* errorName) : errorName(errorName) {}

    const char* name() const noexcept override
    {
        return errorName;
    }
    const char* description() const noexcept override
    {
        return "injected test error";
    }
    int get_errno() const noexcept override
    {
        return EIO;
    }

    const char* errorName;
};

struct SelRecord
{
    std::string redfishId;
    std::string sensorPath;
    std::vector<uint8_t> eventData;
    bool assert;
    uint16_t generatorId;
    std::map<std::string, std::string> addData;
};

TEST(SelWorkerTest, AddSelEntry_FakeIpmiService_RequestsAndErrorsHandled)
{
    auto conn = test_bus::sharedConnection();
    if (!conn)
    {
        GTEST_SKIP() << "D-Bus session bus not available";
    }
    auto& io = test_bus::sharedIo();
    test_bus::requestName(*conn, ipmiService);
    sdbusplus::asio::object_server server(conn, true);
    std::vector<SelRecord> records;

    auto iface = server.add_interface(ipmiObjPath, ipmiIntf);
    iface->register_method(
        ipmiSelAddMethod,
        [&records](
            const std::string& redfishId, const std::string& path,
            const std::vector<uint8_t>& data, bool assert, uint16_t generatorId,
            const std::map<std::string, std::string>& addData) -> uint16_t {
            records.push_back(
                {redfishId, path, data, assert, generatorId, addData});
            if (records.size() == 2)
            {
                // Name containing "Timeout" makes the worker reconnect.
                throw NamedError("org.freedesktop.DBus.Error.Timeout");
            }
            if (records.size() == 3)
            {
                throw NamedError("xyz.openbmc_project.Common.Error.Other");
            }
            return static_cast<uint16_t>(records.size());
        });
    iface->initialize();
    std::shared_ptr<sdbusplus::asio::connection> unused;

    // Successful request with default sensor number.
    addSelEntry(unused, {"Sensor1", "Upper Critical", "/xyz/sensors/s1"},
                {0x01, 0x02}, true);
    ASSERT_TRUE(test_bus::runUntil(
        io, [&records] { return records.size() == 1; }, 10s));
    EXPECT_EQ(records[0].redfishId, "Sensor1 logged a Upper Critical");
    EXPECT_EQ(records[0].sensorPath, "/xyz/sensors/s1");
    EXPECT_EQ(records[0].eventData, (std::vector<uint8_t>{0x01, 0x02}));
    EXPECT_TRUE(records[0].assert);
    EXPECT_EQ(records[0].generatorId, selBMCGenID);
    EXPECT_EQ(records[0].addData.at("SENSOR_NUM"),
              std::to_string(defaultSensorNumber));

    // Timeout error: the worker reconnects and keeps serving.
    addSelEntry(unused, {"Sensor2", "Lower Critical", "/xyz/sensors/s2"},
                {0x03}, false, 7, {{"KEY", "VALUE"}});
    ASSERT_TRUE(test_bus::runUntil(
        io, [&records] { return records.size() == 2; }, 10s));
    EXPECT_FALSE(records[1].assert);
    EXPECT_EQ(records[1].addData.at("SENSOR_NUM"), "7");
    EXPECT_EQ(records[1].addData.at("KEY"), "VALUE");

    // Other errors are logged without reconnecting.
    addSelEntry(unused, {"Sensor3", "Event", "/xyz/sensors/s3"}, {0x04}, true);
    ASSERT_TRUE(test_bus::runUntil(
        io, [&records] { return records.size() == 3; }, 10s));

    // A final request proves the worker is still alive.
    addSelEntry(unused, {"Sensor4", "Event", "/xyz/sensors/s4"}, {0x05}, true);
    ASSERT_TRUE(test_bus::runUntil(
        io, [&records] { return records.size() == 4; }, 10s));
    test_bus::runFor(io, 200ms);
}

} // namespace
