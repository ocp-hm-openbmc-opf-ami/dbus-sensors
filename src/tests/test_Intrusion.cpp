#include "CrashTrace.hpp"
#include "FakeConfig.hpp"
#include "FakeGpiod.hpp"
#include "FakeServices.hpp"
#include "ForkMain.hpp"
#include "SysfsRedirect.hpp"
#include "TestBus.hpp"
#include "Utils.hpp"
#include "VariantVisitors.hpp"

#include <fcntl.h>
#include <sys/ioctl.h>
#include <systemd/sd-bus.h>
#include <unistd.h>

#include <boost/asio/io_context.hpp>
#include <boost/asio/posix/stream_descriptor.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/container/flat_map.hpp>
#include <gpiod.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus/match.hpp>
#include <sdbusplus/message.hpp>

#include <array>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

extern "C"
{
#include <i2c/smbus.h>
#include <linux/i2c-dev.h>
}

// The production main() is renamed so it does not clash with gtest_main; it
// is never called because it creates its own io_context and system bus
// connection and blocks in io.run().
#define main intrusionMain
#include "../intrusion/IntrusionSensorMain.cpp"
#undef main

INSTALL_CRASH_TRACE()

namespace
{

using namespace std::chrono_literals;
using sysfs_redirect::FakeSysfs;

constexpr const char* statusPath = "/xyz/openbmc_project/Chassis/Intrusion";
constexpr const char* statusIface = "xyz.openbmc_project.Chassis.Intrusion";
constexpr const char* hwIntrusion =
    "xyz.openbmc_project.Chassis.Intrusion.Status.HardwareIntrusion";
constexpr const char* normalStatus =
    "xyz.openbmc_project.Chassis.Intrusion.Status.Normal";
constexpr const char* hwmonAlarm = "/sys/class/hwmon/hwmon0/intrusion0_alarm";
constexpr const char* detectedLog = "OpenBMC.0.1.ChassisIntrusionDetected";
constexpr const char* resetLog = "OpenBMC.0.1.ChassisIntrusionReset";
constexpr const char* configRoot =
    "/xyz/openbmc_project/inventory/system/board/";

// The sensors poll once per second; failures back off to five seconds, so
// tests that cause failures run last.
constexpr auto pollWait = 8s;

// Fake PCH behind /dev/i2c-N answering the ioctls used by the SMBus byte read.
struct FakePch
{
    bool failSlave = false;
    bool failFuncs = false;
    bool failRead = false;
    unsigned long funcs = I2C_FUNC_SMBUS_READ_BYTE_DATA;
    uint8_t status = 0;

    void install()
    {
        sysfs_redirect::setI2cIoctlHandler(
            [this](unsigned long request, void* arg) {
                switch (request)
                {
                    case I2C_SLAVE_FORCE:
                        if (failSlave)
                        {
                            errno = EIO;
                            return -1;
                        }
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
                        data->data->byte = status;
                        return 0;
                    }
                    default:
                        errno = ENOTTY;
                        return -1;
                }
            });
    }
};

// sd-bus only lets a message be read once it is sealed.
void sealForReading(sdbusplus::message_t& msg)
{
    EXPECT_GE(sd_bus_message_seal(msg.get(), 1, 0), 0);
    EXPECT_GE(sd_bus_message_rewind(msg.get(), 1), 0);
}

class IntrusionTest : public testing::Test
{
  protected:
    void SetUp() override
    {
        conn = test_bus::sharedConnection();
        const char* session = std::getenv("DBUS_SESSION_BUS_ADDRESS");
        if (!conn || session == nullptr)
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        // The sensor opens the system bus itself to create log entries. Point
        // it at the private test bus so the host system bus is never used.
        setenv("DBUS_SYSTEM_BUS_ADDRESS", session, 1);
        fake_config::ensureMapper(conn, false);
        server = std::make_unique<sdbusplus::asio::object_server>(conn, true);
        objects = std::make_unique<fake_config::Objects>(*server);
        fake = std::make_unique<FakeSysfs>();
        pch = std::make_unique<FakePch>();
        pch->install();
    }

    void TearDown() override
    {
        if (!conn)
        {
            return;
        }
        sensor.reset();
        services.reset();
        test_bus::runFor(io, 50ms);
        objects.reset();
        fake.reset();
    }

    void startServices(std::vector<fake_services::Object> configs = {})
    {
        services =
            std::make_unique<fake_services::Services>(std::move(configs));
        ASSERT_TRUE(services->ok()) << "cannot create the fake services";
    }

    void put(const std::string& path, const std::string& content)
    {
        fake->writeFile(path, content + "\n");
    }

    std::shared_ptr<ChassisIntrusionHwmonSensor> makeHwmon(bool autoRearm)
    {
        return std::make_shared<ChassisIntrusionHwmonSensor>(
            autoRearm, io, *server, "intrusion0_alarm", 5, 1);
    }

    bool waitLogs(size_t count)
    {
        return test_bus::runUntil(
            io, [&] { return services->logMessages().size() >= count; },
            pollWait);
    }

    std::string getStatus()
    {
        std::string status;
        bool done = false;
        conn->async_method_call(
            [&](const boost::system::error_code& ec,
                const std::variant<std::string>& value) {
                if (!ec)
                {
                    status = std::get<std::string>(value);
                }
                done = true;
            },
            conn->get_unique_name(), statusPath,
            "org.freedesktop.DBus.Properties", "Get", statusIface, "Status");
        test_bus::runUntil(io, [&done] { return done; });
        return status;
    }

    void setStatus(const std::string& value)
    {
        bool done = false;
        conn->async_method_call(
            [&done](const boost::system::error_code&) { done = true; },
            conn->get_unique_name(), statusPath,
            "org.freedesktop.DBus.Properties", "Set", statusIface, "Status",
            std::variant<std::string>(value));
        test_bus::runUntil(io, [&done] { return done; });
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    std::unique_ptr<sdbusplus::asio::object_server> server;
    std::unique_ptr<fake_config::Objects> objects;
    std::unique_ptr<FakeSysfs> fake;
    std::unique_ptr<FakePch> pch;
    std::unique_ptr<fake_services::Services> services;
    std::shared_ptr<ChassisIntrusionSensor> sensor;
};

// ---------------------------------------------------------------------------
// Constructors (no polling)
// ---------------------------------------------------------------------------

// The daemon's main(), run in a forked child (see ForkMain.hpp) so its
// start-up code and signal/timer handlers are exercised.
TEST_F(IntrusionTest, Main_RunsInChild_StartsAndStops)
{
    fork_main::run(test_bus::sharedIo(), intrusionMain,
                   std::chrono::milliseconds(6500),
                   [] { fork_main::pokeConfig(sensorType); });
    SUCCEED();
}

TEST_F(IntrusionTest, HwmonConstructor_NoMatchingFile_Throws)
{
    EXPECT_THROW(makeHwmon(true), std::invalid_argument); // no sysfs tree
    fake->makeDirs("/sys/class/hwmon/hwmon0");
    EXPECT_THROW(makeHwmon(true), std::invalid_argument); // no such file
}

TEST_F(IntrusionTest, HwmonConstructor_MultipleFiles_TakesFirst)
{
    put("/sys/class/hwmon/hwmon0/intrusion0_alarm", "0");
    put("/sys/class/hwmon/hwmon1/intrusion0_alarm", "0");
    EXPECT_NO_THROW(makeHwmon(true));
}

TEST_F(IntrusionTest, PchConstructor_InvalidInputs_Throw)
{
    EXPECT_THROW(ChassisIntrusionPchSensor(true, io, *server, -1, 0x50, 1, 0),
                 std::invalid_argument);
    EXPECT_THROW(ChassisIntrusionPchSensor(true, io, *server, 3, 0, 1, 0),
                 std::invalid_argument);
    // No device node for bus 3.
    EXPECT_THROW(ChassisIntrusionPchSensor(true, io, *server, 3, 0x50, 1, 0),
                 std::invalid_argument);
}

TEST_F(IntrusionTest, PchConstructor_DeviceNegotiationFailures_Throw)
{
    fake->writeFile("/dev/i2c-3", "");

    pch->failSlave = true;
    EXPECT_THROW(ChassisIntrusionPchSensor(true, io, *server, 3, 0x50, 1, 0),
                 std::runtime_error);
    pch->failSlave = false;

    pch->failFuncs = true;
    EXPECT_THROW(ChassisIntrusionPchSensor(true, io, *server, 3, 0x50, 1, 0),
                 std::runtime_error);
    pch->failFuncs = false;

    pch->funcs = 0;
    EXPECT_THROW(ChassisIntrusionPchSensor(true, io, *server, 3, 0x50, 1, 0),
                 std::runtime_error);
}

TEST_F(IntrusionTest, GpioConstructor_PinNotFound_Throws)
{
    EXPECT_THROW(ChassisIntrusionGpioSensor(true, io, *server, false, 1, 0),
                 std::invalid_argument);
}

// ---------------------------------------------------------------------------
// Polling behaviour
// ---------------------------------------------------------------------------

TEST_F(IntrusionTest, Hwmon_AutoRearm_FollowsHardwareAndLogsEvents)
{
    ASSERT_NO_FATAL_FAILURE(startServices());
    put(hwmonAlarm, "1");
    auto hwmon = makeHwmon(true);
    sensor = hwmon;
    sensor->start();

    // An external write in automatic mode has no effect.
    setStatus(hwIntrusion);
    EXPECT_EQ(getStatus(), normalStatus);

    ASSERT_TRUE(waitLogs(1));
    EXPECT_EQ(services->logMessages()[0], detectedLog);
    EXPECT_EQ(getStatus(), hwIntrusion);

    // The chassis is closed again.
    put(hwmonAlarm, "0");
    ASSERT_TRUE(waitLogs(2));
    EXPECT_EQ(services->logMessages()[1], resetLog);
    EXPECT_EQ(getStatus(), normalStatus);
}

TEST_F(IntrusionTest, Hwmon_ManualRearm_StaysUntilRearmedExternally)
{
    ASSERT_NO_FATAL_FAILURE(startServices());
    put(hwmonAlarm, "1");
    sensor = makeHwmon(false);
    sensor->start();
    ASSERT_TRUE(waitLogs(1));
    EXPECT_EQ(getStatus(), hwIntrusion);

    // Closing the chassis does not clear the status in manual mode.
    put(hwmonAlarm, "0");
    test_bus::runFor(io, 1600ms);
    EXPECT_EQ(services->logMessages().size(), 1U);
    EXPECT_EQ(getStatus(), hwIntrusion);

    // Only "Normal" is accepted from an external caller.
    setStatus(hwIntrusion);
    EXPECT_EQ(getStatus(), hwIntrusion);
    setStatus(normalStatus);
    ASSERT_TRUE(waitLogs(2));
    EXPECT_EQ(services->logMessages()[1], resetLog);
    EXPECT_EQ(getStatus(), normalStatus);

    // The next reading of the closed chassis completes the rearm.
    test_bus::runFor(io, 1600ms);
    EXPECT_EQ(getStatus(), normalStatus);
}

TEST_F(IntrusionTest, Pch_StatusBitSet_ReportsIntrusion)
{
    ASSERT_NO_FATAL_FAILURE(startServices());
    fake->writeFile("/dev/i2c-3", "");
    pch->status = 0x03; // only bit 0 is the intrusion flag
    auto pchSensor = std::make_shared<ChassisIntrusionPchSensor>(
        true, io, *server, 3, 0x50, 1, 0);
    sensor = pchSensor;
    sensor->start();

    ASSERT_TRUE(waitLogs(1));
    EXPECT_EQ(services->logMessages()[0], detectedLog);
    EXPECT_EQ(getStatus(), hwIntrusion);
}

// ---------------------------------------------------------------------------
// createSensorsFromConfig (Entity Manager served from another thread)
// ---------------------------------------------------------------------------

std::string cfgIface()
{
    return configInterfaceName("ChassisIntrusionSensor");
}

fake_services::Object cfgObject(const std::string& name,
                                const SensorBaseConfigMap& props)
{
    return {configRoot + name, cfgIface(), props};
}

TEST_F(IntrusionTest, CreateSensorsFromConfig_InvalidConfigurations_NoSensor)
{
    std::vector<fake_services::Object> configs;
    configs.push_back({configRoot + std::string("A00"),
                       "xyz.openbmc_project.Configuration.Unrelated",
                       {{"Name", std::string("x")}}});
    configs.push_back(cfgObject("A01", {{"Rearm", std::string("Bogus")}}));
    configs.push_back(cfgObject("A02", {{"Name", std::string("NoClass")}}));
    configs.push_back(cfgObject("A03", {{"Class", std::string("Gpio")}}));
    configs.push_back(cfgObject("A04", {{"Class", std::string("Gpio")},
                                        {"GpioPolarity", std::string("Low")}}));
    configs.push_back(cfgObject("A05", {{"Class", std::string("Gpio")},
                                        {"GpioPolarity", uint64_t{1}}}));
    configs.push_back(cfgObject("A06", {{"Class", std::string("Foo_Hwmon")}}));
    // Supported hwmon class, but the sysfs file does not exist.
    configs.push_back(
        cfgObject("A07", {{"Class", std::string("Aspeed2600_Hwmon")}}));
    configs.push_back(cfgObject("A08", {{"Class", std::string("I2C")}}));
    configs.push_back(cfgObject("A09", {{"Class", std::string("I2C")},
                                        {"Bus", std::string("3")},
                                        {"Address", uint64_t{0x50}}}));
    // No device node for bus 7.
    configs.push_back(cfgObject("A10", {{"Class", std::string("I2C")},
                                        {"Bus", uint64_t{7}},
                                        {"Address", uint64_t{0x50}}}));
    ASSERT_NO_FATAL_FAILURE(startServices(std::move(configs)));
    // A previously created sensor is dropped when nothing matches any more.
    put(hwmonAlarm, "0");
    sensor = makeHwmon(true);
    fake->remove(hwmonAlarm);

    createSensorsFromConfig(io, *server, conn, sensor);

    EXPECT_EQ(sensor, nullptr);
}

TEST_F(IntrusionTest, CreateSensorsFromConfig_HwmonClass_CreatesSensor)
{
    put(hwmonAlarm, "0");
    std::vector<fake_services::Object> configs;
    configs.push_back(
        cfgObject("Z00", {{"Class", std::string("Aspeed2600_Hwmon")},
                          {"Rearm", std::string("Manual")},
                          {"SensorNumber", std::vector<std::string>{"x"}},
                          {"LUN", std::vector<std::string>{"x"}}}));
    ASSERT_NO_FATAL_FAILURE(startServices(std::move(configs)));

    createSensorsFromConfig(io, *server, conn, sensor);

    ASSERT_NE(sensor, nullptr);
    EXPECT_NE(std::dynamic_pointer_cast<ChassisIntrusionHwmonSensor>(sensor),
              nullptr);
}

TEST_F(IntrusionTest, CreateSensorsFromConfig_I2cClass_CreatesPchSensor)
{
    fake->writeFile("/dev/i2c-4", "");
    std::vector<fake_services::Object> configs;
    configs.push_back(cfgObject("Z00", {{"Class", std::string("I2C")},
                                        {"Rearm", std::string("Automatic")},
                                        {"SensorNumber", uint64_t{9}},
                                        {"LUN", uint64_t{2}},
                                        {"Bus", uint64_t{4}},
                                        {"Address", uint64_t{0x50}}}));
    ASSERT_NO_FATAL_FAILURE(startServices(std::move(configs)));

    createSensorsFromConfig(io, *server, conn, sensor);

    ASSERT_NE(sensor, nullptr);
    EXPECT_NE(std::dynamic_pointer_cast<ChassisIntrusionPchSensor>(sensor),
              nullptr);
}

// ---------------------------------------------------------------------------
// LAN status helpers
// ---------------------------------------------------------------------------

class IntrusionLanTest : public IntrusionTest
{
  protected:
    void TearDown() override
    {
        lanStatusMap.clear();
        lanInfoMap.clear();
        pathSuffixMap.clear();
        IntrusionTest::TearDown();
    }

    void sendLanSignal(
        const std::string& path,
        const std::map<std::string, std::variant<std::string, uint64_t>>& props)
    {
        auto msg =
            conn->new_signal(path.c_str(), "org.freedesktop.DBus.Properties",
                             "PropertiesChanged");
        msg.append(std::string("org.freedesktop.network1.Link"), props);
        sealForReading(msg);
        processLanStatusChange(msg);
    }
};

TEST_F(IntrusionLanTest, ProcessLanStatusChange_Variants_UpdatesOnlyOnChange)
{
    pathSuffixMap["32"] = 0;
    lanStatusMap[0] = false;
    lanInfoMap[0] = "LAN0";
    const std::string path = "/org/freedesktop/network1/link/_32";

    sendLanSignal(path, {{"Other", std::string("x")}});             // ignored
    sendLanSignal(path, {{"OperationalState", uint64_t{1}}});       // bad type
    sendLanSignal("/org/freedesktop/network1/link/x",
                  {{"OperationalState", std::string("routable")}}); // no "/_"
    sendLanSignal("/org/freedesktop/network1/link/_",
                  {{"OperationalState", std::string("routable")}}); // short
    sendLanSignal("/org/freedesktop/network1/link/_99",
                  {{"OperationalState", std::string("routable")}}); // unknown
    EXPECT_FALSE(lanStatusMap[0]);

    sendLanSignal(path, {{"OperationalState", std::string("routable")}});
    EXPECT_TRUE(lanStatusMap[0]);
    sendLanSignal(path, {{"OperationalState", std::string("carrier")}});
    EXPECT_TRUE(lanStatusMap[0]); // unchanged
    sendLanSignal(path, {{"OperationalState", std::string("off")}});
    EXPECT_FALSE(lanStatusMap[0]);

    // An interface without a NIC name, and one missing from the status map.
    lanInfoMap.clear();
    lanInfoMap[5] = "Other";
    sendLanSignal(path, {{"OperationalState", std::string("degraded")}});
    EXPECT_TRUE(lanStatusMap[0]);
    lanStatusMap.clear();
    sendLanSignal(path, {{"OperationalState", std::string("routable")}});
    EXPECT_TRUE(lanStatusMap.empty());
}

TEST_F(IntrusionLanTest, InitializeLanStatus_NoEthernetInterfaces_False)
{
    EXPECT_FALSE(initializeLanStatus(conn));
    test_bus::runFor(io, 300ms);
}

TEST_F(IntrusionLanTest, InitializeLanStatus_EthernetPorts_ReadsInitialState)
{
    put("/sys/class/net/eth0/ifindex", "2");
    put("/sys/class/net/eth1/ifindex", "3");
    // networkd reports eth0 (path suffix "32") as routable; eth1 is unknown.
    test_bus::requestName(*conn, "org.freedesktop.network1");
    auto link = server->add_interface("/org/freedesktop/network1/link/_32",
                                      "org.freedesktop.network1.Link");
    link->register_property("OperationalState", std::string("routable"));
    link->initialize();
    objects->add(configRoot + std::string("Nic0"), configInterfaceName("NIC"),
                 {{"Name", std::string("LAN0")}, {"EthIndex", uint64_t{0}}});
    objects->add(configRoot + std::string("Nic1"), configInterfaceName("NIC"),
                 {{"Name", std::string("Bad")},
                  {"EthIndex", std::string("1")}});

    EXPECT_TRUE(initializeLanStatus(conn));

    ASSERT_TRUE(test_bus::runUntil(io, [] {
        return lanStatusMap.contains(0) && lanStatusMap.contains(1) &&
               lanInfoMap.contains(0);
    }));
    EXPECT_TRUE(lanStatusMap[0]);
    EXPECT_FALSE(lanStatusMap[1]);
    EXPECT_EQ(lanInfoMap[0], "LAN0");
    EXPECT_EQ(pathSuffixMap["32"], 0);
    server->remove_interface(link);
}

// ---------------------------------------------------------------------------
// Failure handling: must run last, because a failed read switches the shared
// poll interval to five seconds for the rest of the process.
// ---------------------------------------------------------------------------

TEST_F(IntrusionTest, Hwmon_UnreadableFile_ReadFailureTolerated)
{
    ASSERT_NO_FATAL_FAILURE(startServices());
    put(hwmonAlarm, "abc");
    sensor = makeHwmon(true);
    sensor->start();

    test_bus::runFor(io, 1600ms);
    EXPECT_TRUE(services->logMessages().empty());
    EXPECT_EQ(getStatus(), normalStatus);
}

TEST_F(IntrusionTest, Hwmon_FileRemoved_ReadFailureTolerated)
{
    ASSERT_NO_FATAL_FAILURE(startServices());
    put(hwmonAlarm, "1");
    sensor = makeHwmon(true);
    fake->remove(hwmonAlarm);
    sensor->start();

    test_bus::runFor(io, 1600ms);
    EXPECT_TRUE(services->logMessages().empty());
}

TEST_F(IntrusionTest, Gpio_PinEdges_UpdateSensorState)
{
    ASSERT_NO_FATAL_FAILURE(startServices());
    fake_gpiod::clear();
    fake_gpiod::add("CHASSIS_INTRUSION", 0);
    auto gpioSensor = std::make_shared<ChassisIntrusionGpioSensor>(
        true, io, *server, false, 2, 1);
    gpioSensor->start();
    test_bus::runFor(io, 200ms);
    fake_gpiod::set("CHASSIS_INTRUSION", 1);
    test_bus::runFor(io, 300ms);
    fake_gpiod::set("CHASSIS_INTRUSION", 0);
    test_bus::runFor(io, 300ms);
    gpioSensor.reset();
    test_bus::runFor(io, 100ms);
}

TEST_F(IntrusionTest, Gpio_PinProblems_ConstructionThrows)
{
    ASSERT_NO_FATAL_FAILURE(startServices());
    fake_gpiod::clear();
    EXPECT_ANY_THROW(
        ChassisIntrusionGpioSensor(true, io, *server, false, 2, 1));
    fake_gpiod::add("CHASSIS_INTRUSION", 0).failEventFd = true;
    EXPECT_ANY_THROW(ChassisIntrusionGpioSensor(true, io, *server, true, 2, 1));
}

TEST_F(IntrusionTest, Pch_ReadFails_ToleratedAndNoEventLogged)
{
    ASSERT_NO_FATAL_FAILURE(startServices());
    fake->writeFile("/dev/i2c-3", "");
    pch->failRead = true;
    sensor = std::make_shared<ChassisIntrusionPchSensor>(true, io, *server, 3,
                                                         0x50, 1, 0);
    sensor->start();

    test_bus::runFor(io, 1600ms);
    EXPECT_TRUE(services->logMessages().empty());
}

} // namespace
