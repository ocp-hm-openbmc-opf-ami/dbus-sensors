#include "FakeConfig.hpp"
#include "ForkMain.hpp"
#include "MCUTempSensor.hpp"
#include "SensorPaths.hpp"
#include "SysfsRedirect.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"

#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <boost/asio/io_context.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/container/flat_map.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus/match.hpp>
#include <sdbusplus/message.hpp>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

// The production main() is renamed so it does not clash with gtest_main; it
// is never called because it creates its own io_context and system bus
// connection and blocks in io.run().
#define main mcuTempMain
#include "../mcu/MCUTempSensor.cpp"
#undef main

namespace
{

using namespace std::chrono_literals;
using sysfs_redirect::FakeSysfs;
using thresholds::Direction;
using thresholds::Level;
using thresholds::Threshold;

constexpr const char* configRoot =
    "/xyz/openbmc_project/inventory/system/board/";

// The sensor polls once per second, so every scenario waits a few seconds.
constexpr auto pollWait = 4s;

bool near(double a, double b)
{
    return std::fabs(a - b) < 1e-6;
}

// Fake MCU behind /dev/i2c-N, answering the ioctls the sensor uses.
struct FakeMcu
{
    bool failSlave = false;
    bool failFuncs = false;
    bool failRead = false;
    unsigned long funcs = I2C_FUNC_SMBUS_READ_WORD_DATA;
    int word = 42500;
    unsigned int lastAddress = 0;
    unsigned int lastRegister = 0;

    void install()
    {
        sysfs_redirect::setI2cIoctlHandler(
            [this](unsigned long request, void* arg) {
                return handle(request, arg);
            });
    }

    int handle(unsigned long request, void* arg)
    {
        switch (request)
        {
            case I2C_SLAVE_FORCE:
                if (failSlave)
                {
                    errno = EIO;
                    return -1;
                }
                lastAddress = static_cast<unsigned int>(
                                  reinterpret_cast<uintptr_t>(arg)) &
                              0xffU;
                return 0;
            case I2C_FUNCS:
                if (failFuncs)
                {
                    errno = EIO;
                    return -1;
                }
                *static_cast<unsigned long*>(arg) = funcs;
                return 0;
            case I2C_SMBUS:
            {
                if (failRead)
                {
                    errno = EIO;
                    return -1;
                }
                auto* data = static_cast<i2c_smbus_ioctl_data*>(arg);
                lastRegister = data->command;
                data->data->word = static_cast<uint16_t>(word);
                return 0;
            }
            default:
                errno = ENOTTY;
                return -1;
        }
    }
};

// ---------------------------------------------------------------------------
// Must run before the fake EntityManager is claimed by any fixture.
// ---------------------------------------------------------------------------

TEST(McuCreateSensorsTest, EntityManagerAbsent_ErrorLoggedNothingCreated)
{
    auto conn = test_bus::sharedConnection();
    if (!conn)
    {
        GTEST_SKIP() << "D-Bus session bus not available";
    }
    auto& io = test_bus::sharedIo();
    sdbusplus::asio::object_server server(conn, true);
    boost::container::flat_map<std::string, std::unique_ptr<MCUTempSensor>>
        localSensors;

    createSensors(io, server, localSensors, conn);
    test_bus::runFor(io, 300ms);

    EXPECT_TRUE(localSensors.empty());
}

TEST(McuCreateSensorsTest, NullConnection_NothingCreated)
{
    auto& io = test_bus::sharedIo();
    auto conn = test_bus::sharedConnection();
    if (!conn)
    {
        GTEST_SKIP() << "D-Bus session bus not available";
    }
    sdbusplus::asio::object_server server(conn, true);
    boost::container::flat_map<std::string, std::unique_ptr<MCUTempSensor>>
        localSensors;
    std::shared_ptr<sdbusplus::asio::connection> none;

    createSensors(io, server, localSensors, none);

    EXPECT_TRUE(localSensors.empty());
}

class McuTest : public testing::Test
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
        server->add_manager("/xyz/openbmc_project/inventory");
        objects = std::make_unique<fake_config::Objects>(*server);
        fake = std::make_unique<FakeSysfs>();
        mcu = std::make_unique<FakeMcu>();
        mcu->install();
        sensors.clear();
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

    std::unique_ptr<MCUTempSensor> makeSensor(
        std::vector<Threshold>&& thresholds = {})
    {
        return std::make_unique<MCUTempSensor>(
            conn, io, "Mcu Temp",
            "/xyz/openbmc_project/inventory/system/board/Mcu", *server,
            std::move(thresholds), 4, 0x2f, 0x10);
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    std::unique_ptr<sdbusplus::asio::object_server> server;
    std::unique_ptr<fake_config::Objects> objects;
    std::unique_ptr<FakeSysfs> fake;
    std::unique_ptr<FakeMcu> mcu;
};

// The daemon's main(), run in a forked child (see ForkMain.hpp) so its
// start-up code and signal/timer handlers are exercised.
TEST_F(McuTest, Main_RunsInChild_StartsAndStops)
{
    fork_main::run(test_bus::sharedIo(), mcuTempMain,
                   std::chrono::milliseconds(6500),
                   [] { fork_main::pokeConfig(sensorType); });
    SUCCEED();
}

TEST_F(McuTest, Read_ValidWord_PublishesMilliDegreesAsDegrees)
{
    fake->writeFile("/dev/i2c-4", "");
    auto sensor = makeSensor();
    sensor->init();

    ASSERT_TRUE(test_bus::runUntil(
        io, [&] { return near(sensor->value, 42.5); }, pollWait));
    EXPECT_EQ(sensor->name, "Mcu_Temp");
    EXPECT_EQ(mcu->lastAddress, 0x2fU);
    EXPECT_EQ(mcu->lastRegister, 0x10U);
}

TEST_F(McuTest, Read_ThresholdCrossed_ChecksThresholds)
{
    fake->writeFile("/dev/i2c-4", "");
    mcu->word = 60000;
    auto sensor =
        makeSensor({Threshold(Level::CRITICAL, Direction::HIGH, 50.0, 1.0)});
    sensor->init();

    ASSERT_TRUE(test_bus::runUntil(
        io, [&] { return near(sensor->value, 60.0); }, pollWait));
}

TEST_F(McuTest, Read_EveryFailureMode_CountedAsErrors)
{
    auto sensor = makeSensor();
    sensor->init();
    size_t expected = 0;
    auto waitError = [&] {
        ++expected;
        return test_bus::runUntil(
            io, [&] { return sensor->errCount >= expected; }, pollWait);
    };

    // The device node does not exist.
    EXPECT_TRUE(waitError());

    // The slave address cannot be selected.
    fake->writeFile("/dev/i2c-4", "");
    mcu->failSlave = true;
    EXPECT_TRUE(waitError());
    mcu->failSlave = false;

    // I2C_FUNCS fails.
    mcu->failFuncs = true;
    EXPECT_TRUE(waitError());
    mcu->failFuncs = false;

    // The adapter cannot read words.
    mcu->funcs = 0;
    EXPECT_TRUE(waitError());
    mcu->funcs = I2C_FUNC_SMBUS_READ_WORD_DATA;

    // The word read itself fails.
    mcu->failRead = true;
    EXPECT_TRUE(waitError());
    mcu->failRead = false;

    // And it recovers.
    ASSERT_TRUE(test_bus::runUntil(
        io, [&] { return near(sensor->value, 42.5); }, pollWait));
}

TEST_F(McuTest, Destroy_PollPending_NoCrash)
{
    fake->writeFile("/dev/i2c-4", "");
    auto sensor = makeSensor();
    sensor->init();
    sensor.reset();
    test_bus::runFor(io, 200ms);
    SUCCEED();
}

TEST_F(McuTest, CreateSensors_ConfigurationFromEntityManager_CreatesSensors)
{
    fake->writeFile("/dev/i2c-4", "");
    SensorBaseConfigMap cfg{{"Name", std::string("Mcu One")},
                            {"Bus", uint64_t{4}},
                            {"Address", uint64_t{0x2f}},
                            {"Reg", uint64_t{0x10}},
                            {"Class", std::string("temp")}};
    objects->add(configRoot + std::string("Mcu1"),
                 configInterfaceName("MCUTempSensor"), cfg);
    objects->add(configRoot + std::string("Mcu1"),
                 configInterfaceName("MCUTempSensor") + ".Thresholds0",
                 {{"Severity", 1.0},
                  {"Direction", std::string("greater than")},
                  {"Value", 90.0}});
    // A second sensor whose threshold definition is malformed is still created.
    objects->add(configRoot + std::string("Mcu2"),
                 configInterfaceName("MCUTempSensor"),
                 {{"Name", std::string("Mcu Two")},
                  {"Bus", uint64_t{4}},
                  {"Address", uint64_t{0x2e}},
                  {"Reg", uint64_t{0x11}},
                  {"Class", std::string("temp")}});
    objects->add(configRoot + std::string("Mcu2"),
                 configInterfaceName("MCUTempSensor") + ".Thresholds0",
                 {{"Severity", 1.0},
                  {"Direction", std::string("sideways")},
                  {"Value", 90.0}});
    // An unrelated object is skipped.
    objects->add(configRoot + std::string("Other"),
                 configInterfaceName("Unrelated"),
                 {{"Name", std::string("x")}});

    createSensors(io, *server, sensors, conn);

    ASSERT_TRUE(test_bus::runUntil(io, [&] {
        return sensors.contains("Mcu One") && sensors["Mcu One"];
    }));
    ASSERT_TRUE(test_bus::runUntil(
        io, [&] { return near(sensors["Mcu One"]->value, 42.5); }, pollWait));

    // A second scan replaces the existing sensor.
    const auto* first = sensors["Mcu One"].get();
    createSensors(io, *server, sensors, conn);
    ASSERT_TRUE(test_bus::runUntil(io, [&] {
        return sensors["Mcu One"] != nullptr &&
               sensors["Mcu One"].get() != first;
    }));
}

} // namespace
