#include "CrashTrace.hpp"
#include "FakeConfig.hpp"
#include "ForkMain.hpp"
#include "NVMeBasicContext.hpp"
#include "NVMeSensor.hpp"
#include "SysfsRedirect.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"
#include "VariantVisitors.hpp"

#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <systemd/sd-bus.h>
#include <unistd.h>

#include <boost/asio/io_context.hpp>
#include <boost/container/flat_map.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus.hpp>
#include <sdbusplus/bus/match.hpp>
#include <sdbusplus/message.hpp>
#include <sdbusplus/message/native_types.hpp>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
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
// connection and blocks in io.run(). Renaming it also drops its implicit
// "return 0", so -Wreturn-type is silenced for the included file only.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#define main nvmeSensorMain
#include "../nvme/NVMeSensorMain.cpp"
#undef main
#pragma GCC diagnostic pop

INSTALL_CRASH_TRACE()

namespace
{

using namespace std::chrono_literals;
using sysfs_redirect::FakeSysfs;
using thresholds::Direction;
using thresholds::Level;
using thresholds::Threshold;

constexpr const char* configRoot =
    "/xyz/openbmc_project/inventory/system/board/";
constexpr const char* hostRunning =
    "xyz.openbmc_project.State.Host.HostState.Running";
constexpr const char* hostOff = "xyz.openbmc_project.State.Host.HostState.Off";

// Every poll cycle takes at least one second.
constexpr auto pollWait = 6s;

bool near(double a, double b)
{
    return std::fabs(a - b) < 1e-6;
}

// sd-bus only lets a message be read once it is sealed.
void sealForReading(sdbusplus::message_t& msg)
{
    EXPECT_GE(sd_bus_message_seal(msg.get(), 1, 0), 0);
    EXPECT_GE(sd_bus_message_rewind(msg.get(), 1), 0);
}

// Fake drive behind /dev/i2c-N. The handler runs on the context's worker
// thread, so all state is guarded by a mutex.
class FakeDrive
{
  public:
    struct State
    {
        bool failSlave = false;
        bool failPec = false;
        bool failBlock = false;
        std::vector<uint8_t> block{0x20, 0x00, 45, 0x00, 0x00, 0x00};
        int blockReads = 0;
        int pecRequests = 0;
    };

    void install()
    {
        sysfs_redirect::setI2cIoctlHandler(
            [this](unsigned long request, void* arg) {
                return handle(request, arg);
            });
    }

    template <typename Fn>
    void update(Fn&& fn)
    {
        std::lock_guard<std::mutex> lock(mutex);
        fn(state);
    }

    int blockReads()
    {
        std::lock_guard<std::mutex> lock(mutex);
        return state.blockReads;
    }

  private:
    int handle(unsigned long request, void* arg)
    {
        std::lock_guard<std::mutex> lock(mutex);
        switch (request)
        {
            case I2C_SLAVE:
                if (state.failSlave)
                {
                    errno = EIO;
                    return -1;
                }
                return 0;
            case I2C_PEC:
                ++state.pecRequests;
                if (state.failPec)
                {
                    errno = EIO;
                    return -1;
                }
                return 0;
            case I2C_SMBUS:
            {
                auto* args = static_cast<i2c_smbus_ioctl_data*>(arg);
                if (state.failBlock || args->size != I2C_SMBUS_BLOCK_DATA)
                {
                    errno = EIO;
                    return -1;
                }
                ++state.blockReads;
                args->data->block[0] = static_cast<uint8_t>(state.block.size());
                std::memcpy(&args->data->block[1], state.block.data(),
                            state.block.size());
                return 0;
            }
            default:
                errno = ENOTTY;
                return -1;
        }
    }

    std::mutex mutex;
    State state;
};

// Host state service on the shared connection; the sensors only read while
// the host is running.
std::shared_ptr<sdbusplus::asio::dbus_interface>& hostIface()
{
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
    static auto* iface = new std::shared_ptr<sdbusplus::asio::dbus_interface>;
    return *iface;
}

void ensureHostRunning(const std::shared_ptr<sdbusplus::asio::connection>& conn,
                       boost::asio::io_context& io)
{
    static bool done = false;
    if (done)
    {
        return;
    }
    done = true;
    test_bus::requestName(*conn, "xyz.openbmc_project.State.Host0");
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
    auto* hostServer = new sdbusplus::asio::object_server(conn, true);
    hostIface() = hostServer->add_interface("/xyz/openbmc_project/state/host0",
                                            "xyz.openbmc_project.State.Host");
    hostIface()->register_property("CurrentHostState",
                                   std::string(hostRunning));
    hostIface()->initialize();
    setupPowerMatch(conn);
    test_bus::runUntil(io, [] { return isPowerOn(); });
}

// Exposes the protected polling state of the context.
class TestContext : public NVMeBasicContext
{
  public:
    using NVMeBasicContext::NVMeBasicContext;

    void pointCursorAt(const std::shared_ptr<NVMeSensor>& sensor)
    {
        pollCursor = std::find(sensors.begin(), sensors.end(), sensor);
    }

    bool cursorIsValid() const
    {
        return pollCursor == sensors.end() ||
               std::find(sensors.begin(), sensors.end(), *pollCursor) !=
                   sensors.end();
    }

    size_t sensorCount() const
    {
        return sensors.size();
    }
};

// The constructor creates two pipes; running out of descriptors makes it
// throw (first with no room for the request pipe, then with room for it but
// not for the response pipe, which must release the request pipe again).
TEST(NvmeBasicContextTest, Construct_OutOfDescriptors_ThrowsAndCleansUp)
{
    auto& io = test_bus::sharedIo();
    int highest = 0;
    for (const auto& entry :
         std::filesystem::directory_iterator("/proc/self/fd"))
    {
        highest =
            std::max(highest, std::stoi(entry.path().filename().string()));
    }
    struct rlimit original{};
    ASSERT_EQ(getrlimit(RLIMIT_NOFILE, &original), 0);

    for (int spare : {0, 2})
    {
        struct rlimit limited = original;
        limited.rlim_cur = static_cast<rlim_t>(highest + 1 + spare);
        ASSERT_EQ(setrlimit(RLIMIT_NOFILE, &limited), 0);
        bool threw = false;
        try
        {
            NVMeBasicContext context(io, 0);
        }
        catch (...)
        {
            threw = true;
        }
        ASSERT_EQ(setrlimit(RLIMIT_NOFILE, &original), 0);
        EXPECT_TRUE(threw) << "spare descriptors: " << spare;
    }
}

class NvmeTest : public testing::Test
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
        ensureHostRunning(conn, io);
        server = std::make_unique<sdbusplus::asio::object_server>(conn, true);
        objects = std::make_unique<fake_config::Objects>(*server);
        fake = std::make_unique<FakeSysfs>();
        drive = std::make_unique<FakeDrive>();
        drive->install();
    }

    void TearDown() override
    {
        if (!conn)
        {
            return;
        }
        nvmeDeviceMap.clear();
        test_bus::runFor(io, 50ms);
        objects.reset();
        fake.reset();
    }

    std::shared_ptr<NVMeSensor> makeSensor(
        const std::string& name, int bus,
        std::vector<Threshold>&& thresholds = {}, bool pec = false)
    {
        return std::make_shared<NVMeSensor>(
            *server, io, conn, name, std::move(thresholds),
            "/xyz/openbmc_project/inventory/system/board/" + name, bus, 0x6a,
            pec);
    }

    void addDevice(int bus)
    {
        fake->writeFile("/dev/i2c-" + std::to_string(bus), "");
    }

    void addNvmeConfig(const std::string& objName,
                       const SensorBaseConfigMap& props)
    {
        objects->add(configRoot + objName,
                     configInterfaceName(NVMeSensor::sensorType), props);
    }

    void settle()
    {
        test_bus::runFor(io, 400ms);
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    std::unique_ptr<sdbusplus::asio::object_server> server;
    std::unique_ptr<fake_config::Objects> objects;
    std::unique_ptr<FakeSysfs> fake;
    std::unique_ptr<FakeDrive> drive;
};

// ---------------------------------------------------------------------------
// NVMeSensor
// ---------------------------------------------------------------------------

// The daemon's main(), run in a forked child (see ForkMain.hpp) so its
// start-up code and signal/timer handlers are exercised.
TEST_F(NvmeTest, Main_RunsInChild_StartsAndStops)
{
    fork_main::run(test_bus::sharedIo(), nvmeSensorMain,
                   std::chrono::milliseconds(6500),
                   [] { fork_main::pokeConfig(NVMeSensor::sensorType); });
    SUCCEED();
}

TEST_F(NvmeTest, Sensor_NegativeBus_Throws)
{
    EXPECT_THROW(makeSensor("Drive", -1), std::invalid_argument);
}

TEST_F(NvmeTest, Sensor_Sample_BacksOffWhileInError)
{
    auto sensor = makeSensor("Drive", 3);
    EXPECT_FALSE(sensor->inError() && sensor->sample());
    EXPECT_TRUE(sensor->sample()); // healthy sensors are always sampled

    for (size_t i = 0; i < errorThreshold; ++i)
    {
        sensor->incrementError();
    }
    ASSERT_TRUE(sensor->inError());

    // A failed drive is only sampled once every five minutes of ticks.
    int sampled = 0;
    for (int tick = 0; tick < 300; ++tick)
    {
        sampled += sensor->sample() ? 1 : 0;
    }
    EXPECT_EQ(sampled, 1);

    sensor->markFunctional(true);
    EXPECT_TRUE(sensor->sample());
}

// ---------------------------------------------------------------------------
// NVMeContext sensor list management
// ---------------------------------------------------------------------------

TEST_F(NvmeTest, Context_NegativeRootBus_Throws)
{
    EXPECT_THROW(NVMeBasicContext(io, -1), std::invalid_argument);
}

TEST_F(NvmeTest, Context_AddFindAndRemoveSensors_KeepsCursorValid)
{
    auto a = makeSensor("DriveA", 3);
    auto b = makeSensor("DriveB", 3);
    auto c = makeSensor("DriveC", 3);
    auto stranger = makeSensor("Stranger", 3);
    auto ctx = std::make_shared<TestContext>(io, 3);
    ctx->addSensor(a);
    ctx->addSensor(b);
    ctx->addSensor(c);

    EXPECT_EQ(ctx->getSensorAtPath(a->configurationPath), a);
    EXPECT_FALSE(ctx->getSensorAtPath("/nowhere").has_value());

    // Removing an unknown sensor changes nothing.
    ctx->removeSensor(stranger);
    EXPECT_EQ(ctx->sensorCount(), 3U);

    // Not polling: simply removed.
    ctx->removeSensor(c);
    EXPECT_EQ(ctx->sensorCount(), 2U);

    // Polling another sensor: the cursor is unaffected.
    ctx->pointCursorAt(a);
    ctx->removeSensor(b);
    EXPECT_EQ(ctx->sensorCount(), 1U);
    EXPECT_TRUE(ctx->cursorIsValid());

    // Removing the sensor being polled advances the cursor.
    ctx->pointCursorAt(a);
    ctx->removeSensor(a);
    EXPECT_EQ(ctx->sensorCount(), 0U);
    EXPECT_TRUE(ctx->cursorIsValid());

    ctx->close();
}

// ---------------------------------------------------------------------------
// processResponse
// ---------------------------------------------------------------------------

TEST_F(NvmeTest, ProcessResponse_Payloads_UpdateOrCountErrors)
{
    auto sensor = makeSensor("Drive", 3);
    NVMeBasicContext ctx(io, 3);
    std::array<uint8_t, 8> msg{};

    // Missing or too short data counts as an error.
    ctx.processResponse(sensor, nullptr, 0);
    ctx.processResponse(sensor, msg.data(), 5);
    EXPECT_EQ(sensor->errCount, 2U);

    // Drive not ready, or not functional.
    msg = {0x60, 0, 40, 0, 0, 0, 0, 0};
    ctx.processResponse(sensor, msg.data(), 6);
    msg = {0x00, 0, 40, 0, 0, 0, 0, 0};
    ctx.processResponse(sensor, msg.data(), 6);

    // Temperature unavailable (0x80) or sensor failure (0x81).
    msg = {0x20, 0, 0x80, 0, 0, 0, 0, 0};
    ctx.processResponse(sensor, msg.data(), 6);
    msg = {0x20, 0, 0x81, 0, 0, 0, 0, 0};
    ctx.processResponse(sensor, msg.data(), 6);
    EXPECT_EQ(sensor->errCount, 4U);

    msg = {0x20, 0, 37, 0, 0, 0, 0, 0};
    ctx.processResponse(sensor, msg.data(), 6);
    EXPECT_TRUE(near(sensor->value, 37.0));
}

// ---------------------------------------------------------------------------
// Polling through the worker thread
// ---------------------------------------------------------------------------

TEST_F(NvmeTest, Poll_ValidBlock_PublishesTemperature)
{
    addDevice(3);
    auto sensor = makeSensor("Drive", 3, {}, true);
    auto ctx = std::make_shared<NVMeBasicContext>(io, 3);
    ctx->addSensor(sensor);
    ctx->pollNVMeDevices();

    const bool reached = test_bus::runUntil(
        io, [&] { return near(sensor->value, 45.0); }, pollWait);
    EXPECT_TRUE(reached) << "blockReads=" << drive->blockReads() << " errCount="
                         << sensor->errCount << " value=" << sensor->value
                         << " good=" << sensor->readingStateGood();
    ctx->close();
}

TEST_F(NvmeTest, Poll_EveryFailureMode_CountedAsErrors)
{
    auto sensor = makeSensor("Drive", 3, {}, true);
    auto ctx = std::make_shared<NVMeBasicContext>(io, 3);
    ctx->addSensor(sensor);
    ctx->pollNVMeDevices(); // no device node yet
    size_t expected = 0;
    auto waitError = [&] {
        ++expected;
        return test_bus::runUntil(
            io, [&] { return sensor->errCount >= expected; }, pollWait);
    };

    EXPECT_TRUE(waitError());

    addDevice(3);
    drive->update([](auto& s) { s.failSlave = true; });
    EXPECT_TRUE(waitError());

    drive->update([](auto& s) {
        s.failSlave = false;
        s.failPec = true;
    });
    EXPECT_TRUE(waitError());

    drive->update([](auto& s) {
        s.failPec = false;
        s.failBlock = true;
    });
    EXPECT_TRUE(waitError());

    drive->update([](auto& s) { s.failBlock = false; });
    ASSERT_TRUE(test_bus::runUntil(
        io, [&] { return near(sensor->value, 45.0); }, pollWait));
    ctx->close();
}

// ---------------------------------------------------------------------------
// Configuration handling
// ---------------------------------------------------------------------------

TEST_F(NvmeTest, CreateSensors_Configuration_CreatesContextsAndSensors)
{
    addDevice(3);
    addDevice(4);
    // Bus 4 sits behind a mux on bus 3; bus 6's mux link is malformed.
    fake->makeDirs("/sys/devices/platform/i2c-3/3-0070");
    fake->link("/sys/bus/i2c/devices/i2c-4/mux_device",
               "/sys/devices/platform/i2c-3/3-0070");
    fake->makeDirs("/sys/devices/platform/nodash");
    fake->link("/sys/bus/i2c/devices/i2c-6/mux_device",
               "/sys/devices/platform/nodash");

    addNvmeConfig("Drive0", {{"Name", std::string("Drive 0")},
                             {"Bus", uint64_t{3}},
                             {"Address", uint64_t{0x6a}},
                             {"PEC", std::string("Required")}});
    addNvmeConfig("Drive1",
                  {{"Name", std::string("Drive 1")}, {"Bus", uint64_t{4}}});
    addNvmeConfig("Bad0", {{"Name", std::string("NoBus")}});
    addNvmeConfig("Bad1", {{"Bus", uint64_t{3}}});
    addNvmeConfig("Bad2",
                  {{"Name", std::string("BadMux")}, {"Bus", uint64_t{6}}});
    addNvmeConfig("Bad3",
                  {{"Name", std::string("Negative")}, {"Bus", int64_t{-1}}});
    objects->add(configRoot + std::string("Drive0"),
                 configInterfaceName(NVMeSensor::sensorType) + ".Thresholds0",
                 {{"Severity", 1.0},
                  {"Direction", std::string("greater than")},
                  {"Value", 70.0}});

    createSensors(io, *server, conn);

    ASSERT_TRUE(test_bus::runUntil(io, [] { return !nvmeDeviceMap.empty(); }));
    // Both drives share the root bus 3 context.
    EXPECT_EQ(nvmeDeviceMap.size(), 1U);
    ASSERT_TRUE(nvmeDeviceMap.contains(3));
    EXPECT_TRUE(nvmeDeviceMap[3]
                    ->getSensorAtPath(std::string(configRoot) + "Drive0")
                    .has_value());
    EXPECT_TRUE(nvmeDeviceMap[3]
                    ->getSensorAtPath(std::string(configRoot) + "Drive1")
                    .has_value());

    // A rescan closes the previous contexts and rebuilds them.
    createSensors(io, *server, conn);
    settle();
    EXPECT_EQ(nvmeDeviceMap.size(), 1U);
}

TEST_F(NvmeTest, InterfaceRemoved_MatchingConfiguration_RemovesSensor)
{
    auto sensor = makeSensor("Drive", 3);
    auto ctx = std::make_shared<NVMeBasicContext>(io, 3);
    ctx->addSensor(sensor);
    NVMEMap map;
    map[3] = ctx;

    auto send = [&](const std::string& iface) {
        auto msg = conn->new_signal("/xyz/openbmc_project/inventory",
                                    "org.freedesktop.DBus.ObjectManager",
                                    "InterfacesRemoved");
        msg.append(sdbusplus::message::object_path(sensor->configurationPath),
                   std::vector<std::string>{iface});
        sealForReading(msg);
        interfaceRemoved(msg, map);
    };

    send("xyz.openbmc_project.Other");
    EXPECT_TRUE(ctx->getSensorAtPath(sensor->configurationPath).has_value());

    send(sensor->configInterface);
    EXPECT_FALSE(ctx->getSensorAtPath(sensor->configurationPath).has_value());

    // A path no context knows about is ignored.
    auto other = conn->new_signal("/xyz/openbmc_project/inventory",
                                  "org.freedesktop.DBus.ObjectManager",
                                  "InterfacesRemoved");
    other.append(sdbusplus::message::object_path("/unknown"),
                 std::vector<std::string>{sensor->configInterface});
    sealForReading(other);
    interfaceRemoved(other, map);
}

// ---------------------------------------------------------------------------
// Must run last: it switches the host off for the rest of the process.
// ---------------------------------------------------------------------------

TEST_F(NvmeTest, Poll_HostOff_ReadingsSuppressed)
{
    addDevice(3);
    hostIface()->set_property("CurrentHostState", std::string(hostOff));
    ASSERT_TRUE(test_bus::runUntil(io, [] { return !isPowerOn(); }));

    auto sensor = makeSensor("Drive", 3);
    auto ctx = std::make_shared<NVMeBasicContext>(io, 3);
    ctx->addSensor(sensor);
    ctx->pollNVMeDevices();

    test_bus::runFor(io, 2500ms);
    EXPECT_TRUE(std::isnan(sensor->value));
    EXPECT_EQ(drive->blockReads(), 0);
    ctx->close();
}

} // namespace
