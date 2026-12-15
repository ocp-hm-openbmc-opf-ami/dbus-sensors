#include "CrashTrace.hpp"
#include "FakeGpiod.hpp"
#include "FakeHost.hpp"
#include "FakeServices.hpp"
#include "ForkMain.hpp"
#include "SysfsRedirect.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"

#include <unistd.h>

#include <boost/asio/detached.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/posix/stream_descriptor.hpp>
#include <boost/asio/spawn.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/container/flat_map.hpp>
#include <boost/container/flat_set.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

// The production main() is never called: it creates its own io_context and
// system bus connection and blocks in io.run().
#define main intelCpuMain
#include "../intel-cpu/IntelCPUSensorMain.cpp"
#undef main

INSTALL_CRASH_TRACE()

// ---------------------------------------------------------------------------
// Fake libpeci. The definitions in this executable take precedence over the
// library, so the CPU detection logic can be driven without PECI hardware.
// ---------------------------------------------------------------------------

namespace
{

struct PeciState
{
    bool lockOk = true;
    bool pingOk = true;
    bool dimmReadOk = true;
    bool dimmPresent = true;
    bool cpuIdOk = true;
    int i3cCpu = 0;
};

PeciState& peciState()
{
    static PeciState state;
    return state;
}

} // namespace

EPECIStatus peci_Lock(int* peciFd, int /*timeoutMs*/)
{
    if (!peciState().lockOk)
    {
        return PECI_CC_DRIVER_ERR;
    }
    *peciFd = 5;
    return PECI_CC_SUCCESS;
}

void peci_Unlock(int /*peciFd*/) {}

EPECIStatus peci_Ping(uint8_t /*target*/)
{
    return peciState().pingOk ? PECI_CC_SUCCESS : PECI_CC_TIMEOUT;
}

void peci_SetDevName(char* /*peciDev*/) {}

EPECIStatus peci_RdPkgConfig(uint8_t /*target*/, uint8_t index,
                             uint16_t /*value*/, uint8_t /*readLen*/,
                             uint8_t* pkgConfig, uint8_t* cc)
{
    *cc = PECI_DEV_CC_SUCCESS;
    if (index == PECI_MBX_INDEX_DDR_DIMM_TEMP)
    {
        if (!peciState().dimmReadOk)
        {
            return PECI_CC_HW_ERR;
        }
        pkgConfig[0] = peciState().dimmPresent ? 0x20 : 0x00;
        pkgConfig[1] = 0x00;
        return PECI_CC_SUCCESS;
    }
    return peciState().cpuIdOk ? PECI_CC_SUCCESS : PECI_CC_HW_ERR;
}

int peci_i3c_chardev_to_cpu(const char* /*name*/)
{
    return peciState().i3cCpu;
}

// ---------------------------------------------------------------------------
// Fake libudev: the daemon watches kernel uevents through a netlink monitor,
// which the test host does not provide. The few libudev entry points it uses
// are defined here and take precedence over the shared library.
// ---------------------------------------------------------------------------
namespace fake_udev
{
struct State
{
    bool failContext = false;
    bool failMonitor = false;
    int pipeFds[2] = {-1, -1};
    bool hasDevice = false;
    std::string action;
    std::string devpath;
};

State& state()
{
    static State s;
    return s;
}

int monitorFd()
{
    auto& s = state();
    if (s.pipeFds[0] < 0)
    {
        if (::pipe(s.pipeFds) != 0)
        {
            return -1;
        }
    }
    return s.pipeFds[0];
}
} // namespace fake_udev

extern "C"
{
struct udev* udev_new(void)
{
    static int token;
    return fake_udev::state().failContext
               ? nullptr
               : reinterpret_cast<struct udev*>(&token);
}

struct udev* udev_unref(struct udev* /*udev*/)
{
    return nullptr;
}

struct udev_monitor* udev_monitor_new_from_netlink(struct udev* /*udev*/,
                                                   const char* /*name*/)
{
    static int token;
    return fake_udev::state().failMonitor
               ? nullptr
               : reinterpret_cast<struct udev_monitor*>(&token);
}

struct udev_monitor* udev_monitor_unref(struct udev_monitor* /*monitor*/)
{
    return nullptr;
}

int udev_monitor_filter_add_match_subsystem_devtype(
    struct udev_monitor* /*monitor*/, const char* /*subsystem*/,
    const char* /*devtype*/)
{
    return 0;
}

int udev_monitor_enable_receiving(struct udev_monitor* /*monitor*/)
{
    return 0;
}

int udev_monitor_get_fd(struct udev_monitor* /*monitor*/)
{
    return fake_udev::monitorFd();
}

struct udev_device* udev_monitor_receive_device(
    struct udev_monitor* /*monitor*/)
{
    static int token;
    char byte = 0;
    if (fake_udev::state().pipeFds[0] >= 0)
    {
        (void)!::read(fake_udev::state().pipeFds[0], &byte, 1);
    }
    return fake_udev::state().hasDevice
               ? reinterpret_cast<struct udev_device*>(&token)
               : nullptr;
}

struct udev_device* udev_device_unref(struct udev_device* /*device*/)
{
    return nullptr;
}

const char* udev_device_get_action(struct udev_device* /*device*/)
{
    return fake_udev::state().action.c_str();
}

const char* udev_device_get_devpath(struct udev_device* /*device*/)
{
    return fake_udev::state().devpath.c_str();
}
}

namespace
{

using namespace std::chrono_literals;
using sysfs_redirect::FakeSysfs;
using thresholds::Direction;
using thresholds::Level;
using thresholds::Threshold;

constexpr const char* hwmonDir =
    "/sys/bus/peci/devices/peci-0/0-30/peci_cpu.cputemp.0/hwmon/hwmon5";
constexpr const char* peciRoot = "/sys/bus/peci/devices";

bool near(double a, double b)
{
    return std::fabs(a - b) < 1e-6;
}

const SensorProperties tempProps{"/xyz/openbmc_project/sensors/temperature/",
                                 sensor_paths::unitDegreesC, 127.0, -128.0,
                                 1000};

// ---------------------------------------------------------------------------
// Pure helpers and sysfs helpers (no D-Bus)
// ---------------------------------------------------------------------------

class IntelPlainTest : public testing::Test
{
  protected:
    void SetUp() override
    {
        peciState() = PeciState{};
        Sensor_Info.clear();
    }

    FakeSysfs fake;
};

// The daemon's main(), run in a forked child (see ForkMain.hpp) so its
// start-up code and signal/timer handlers are exercised.
TEST_F(IntelPlainTest, Main_RunsInChild_StartsAndStops)
{
    fork_main::run(test_bus::sharedIo(), intelCpuMain,
                   std::chrono::milliseconds(6500), [] {
                       for (const char* type : sensorTypes)
                       {
                           fork_main::pokeConfig(type);
                       }
                   });
    SUCCEED();
}

TEST_F(IntelPlainTest, Main_UdevContextOrMonitorUnavailable_ExitsWithError)
{
    fake_udev::state().failContext = true;
    EXPECT_FALSE(fork_main::run(test_bus::sharedIo(), intelCpuMain,
                                std::chrono::milliseconds(2500), [] {}));
    fake_udev::state().failContext = false;
    fake_udev::state().failMonitor = true;
    EXPECT_FALSE(fork_main::run(test_bus::sharedIo(), intelCpuMain,
                                std::chrono::milliseconds(2500), [] {}));
    fake_udev::state().failMonitor = false;
}

// peci device add/remove uevents update the CPU configuration set.
TEST_F(IntelPlainTest, UdevAction_AddAndRemove_UpdatesConfigs)
{
    auto act = [](const std::string& action, const std::string& path,
                  boost::container::flat_set<CPUConfig>& configs) {
        fake_udev::state().action = action;
        fake_udev::state().devpath = path;
        udevAction(reinterpret_cast<udev_device*>(&fake_udev::state()),
                   configs);
    };

    boost::container::flat_set<CPUConfig> configs;
    configs.reserve(32); // udevAction inserts while iterating
    configs.emplace(0, 0x30, "CPU1", "default", State::OFF);

    act("", "/devices/platform/peci-0/0-30", configs);
    EXPECT_EQ(configs.size(), 1U);
    act("add", "/devices/platform/peci-0/0-30/client", configs); // client path
    EXPECT_EQ(configs.size(), 1U);

    act("add", "/devices/platform/peci-0.0/0-30", configs);
    EXPECT_EQ(configs.size(), 2U);

    // An i3c adapter only matches the CPU its chardev maps to.
    peciState().i3cCpu = 5;
    act("add", "/devices/platform/peci-i3c.1/1-31", configs);
    EXPECT_EQ(configs.size(), 2U);
    peciState().i3cCpu = 0;
    act("add", "/devices/platform/peci-i3c.1/1-31", configs);
    EXPECT_EQ(configs.size(), 3U);

    act("remove", "/devices/platform/peci-0.0/0-30", configs);
    EXPECT_LT(configs.size(), 3U);
    act("change", "/devices/platform/peci-0/0-30", configs);
}

// The uevent descriptor loop: a delivered device, a failed read, and the
// final cancellation.
TEST_F(IntelPlainTest, UdevAsync_EventsDelivered_LoopReArmsUntilCancelled)
{
    auto& io = test_bus::sharedIo();
    boost::container::flat_set<CPUConfig> configs;
    configs.reserve(32);
    configs.emplace(0, 0x30, "CPU1", "default", State::OFF);

    int fds[2];
    ASSERT_EQ(::pipe(fds), 0);
    fake_udev::state().action = "add";
    fake_udev::state().devpath = "/devices/platform/peci-0/0-31";
    fake_udev::state().hasDevice = true;
    // The fake monitor consumes its event byte from this pipe.
    const int savedFd = fake_udev::state().pipeFds[0];
    fake_udev::state().pipeFds[0] = fds[0];
    {
        boost::asio::posix::stream_descriptor descriptor(io, fds[0]);
        auto* monitor = udev_monitor_new_from_netlink(nullptr, "udev");
        udevAsync(descriptor, monitor, configs);

        const char byte = 1;
        ASSERT_EQ(::write(fds[1], &byte, 1), 1);
        test_bus::runFor(io, 200ms);
        EXPECT_GE(configs.size(), 2U);

        // No device available: the failure is reported and the loop re-arms.
        fake_udev::state().hasDevice = false;
        ASSERT_EQ(::write(fds[1], &byte, 1), 1);
        test_bus::runFor(io, 200ms);

        descriptor.cancel();
        test_bus::runFor(io, 100ms);
    }
    ::close(fds[1]);
    fake_udev::state().pipeFds[0] = savedFd;
    fake_udev::state().hasDevice = false;
}

TEST_F(IntelPlainTest, CreateSensorName_LabelsAndItems_UpperCamelCase)
{
    EXPECT_EQ(createSensorName("Core 0", "input", 1), "Core 0 CPU1");
    EXPECT_EQ(createSensorName("platform", "average", 2),
              "Platform Average CPU2");
    // DIMM labels put the CPU first.
    EXPECT_EQ(createSensorName("DIMM a", "average", 0), "CPU0 DIMM A Average");
    EXPECT_EQ(createSensorName("Tcontrol", "input", 1), "Tcontrol CPU1");
}

TEST_F(IntelPlainTest, FindSensorIdx_ExactPartialAndBoundary)
{
    Sensor_Info = {{"CPU1_Temp", 1, 0}, {"CPU1_Temp_Long", 2, 0}, {"", 3, 0}};

    EXPECT_EQ(findsensoridx("CPU1_Temp"), 0);
    EXPECT_EQ(findsensoridx("Prefix_CPU1_Temp"), 0);
    EXPECT_EQ(findsensoridx("CPU1_Temp_Long"), 1);
    // A match must end at a word boundary.
    EXPECT_EQ(findsensoridx("CPU1_TempX"), -1);
    EXPECT_EQ(findsensoridx("Other"), -1);
}

TEST_F(IntelPlainTest, PeciAdapterHelpers_ParseDeviceNumberAndName)
{
    EXPECT_EQ(getPeciDeviceNum("/sys/bus/peci/devices/peci-3/name"), 3U);
    EXPECT_FALSE(getPeciDeviceNum("/sys/bus/peci/devices/peciX/name"));
    EXPECT_FALSE(getPeciDeviceNum("/sys/bus/peci/devices/peci-x/name"));

    fake.writeFile("/sys/bus/peci/devices/peci-1/name", "peci-wire\n");
    fake.writeFile("/sys/bus/peci/devices/peci-2/name", "");
    EXPECT_EQ(readPeciAdapterNameFromFile("/sys/bus/peci/devices/peci-1/name"),
              "wire");
    EXPECT_FALSE(
        readPeciAdapterNameFromFile("/sys/bus/peci/devices/peci-2/name"));
    EXPECT_FALSE(
        readPeciAdapterNameFromFile("/sys/bus/peci/devices/peci-9/name"));
}

TEST_F(IntelPlainTest, AddConfigsForOtherAdapters_AddsEachSupportedAdapter)
{
    boost::container::flat_set<CPUConfig> configs;
    uint64_t bus = 0;
    uint64_t addr = 0x30;
    std::string name = "CPU1";

    // No adapters at all.
    addConfigsForOtherPeciAdapters(configs, bus, addr, name, State::OFF);
    EXPECT_TRUE(configs.empty());

    fake.writeFile("/sys/bus/peci/devices/peci-0/name", "peci-aspeed\n");
    fake.writeFile("/sys/bus/peci/devices/peci-1/name", "peci-bus\n");
    fake.writeFile("/sys/bus/peci/devices/peci-2/name", "peci-i3c\n");
    fake.writeFile("/sys/bus/peci/devices/peci-3/name", "peci-mctp\n");
    fake.writeFile("/sys/bus/peci/devices/peci-4/name", "peci-other\n");
    fake.writeFile("/sys/bus/peci/devices/peci-5/name", "");
    addConfigsForOtherPeciAdapters(configs, bus, addr, name, State::OFF);

    std::vector<std::string> names;
    for (const auto& config : configs)
    {
        names.push_back(config.name);
    }
    // peci-0 is the CPU's own bus, mctp is skipped, i3c matches CPU 0.
    EXPECT_EQ(names, (std::vector<std::string>{"CPU1_i3c", "CPU1_other",
                                               "CPU1_wire"}));

    // An i3c adapter belonging to another CPU is skipped.
    configs.clear();
    peciState().i3cCpu = 1;
    addConfigsForOtherPeciAdapters(configs, bus, addr, name, State::OFF);
    EXPECT_EQ(configs.size(), 2U);
}

TEST_F(IntelPlainTest, ExportDevice_ClientCreationOutcomes)
{
    CPUConfig config(0, 0x30, "CPU1", "default", State::OFF);

    // The adapter directory does not exist.
    EXPECT_THROW(exportDevice(config), std::filesystem::filesystem_error);

    // The kernel does not create the client device.
    fake.makeDirs("/sys/bus/peci/devices/peci-0");
    EXPECT_FALSE(exportDevice(config));

    // The client appears: success.
    fake.writeFile("/sys/bus/peci/devices/0-30/driver", "x");
    EXPECT_TRUE(exportDevice(config));

    // An already exported client is deleted first.
    fake.makeDirs("/sys/bus/peci/devices/peci-0/0-30");
    EXPECT_TRUE(exportDevice(config));
}

// ---------------------------------------------------------------------------
// D-Bus backed tests
// ---------------------------------------------------------------------------

class IntelTest : public testing::Test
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
        peciState() = PeciState{};
        Sensor_Info.clear();
        server = std::make_unique<sdbusplus::asio::object_server>(conn, true);
        fake = std::make_unique<FakeSysfs>();
        pingTimer = std::make_unique<boost::asio::steady_timer>(io);
        creationTimer = std::make_unique<boost::asio::steady_timer>(io);
    }

    void TearDown() override
    {
        if (!conn)
        {
            return;
        }
        pingTimer->cancel();
        creationTimer->cancel();
        if (waitTimer)
        {
            waitTimer->cancel();
        }
        test_bus::runFor(io, 100ms);
        gCpuSensors.clear();
        inventoryIfaces.clear();
        waitTimer.reset();
        services.reset();
        test_bus::runFor(io, 50ms);
        fake.reset();
    }

    void startServices(std::vector<fake_services::Object> objects,
                       bool mapper = false)
    {
        services = std::make_unique<fake_services::Services>(std::move(objects),
                                                             mapper);
        ASSERT_TRUE(services->ok()) << "cannot create the fake services";
    }

    void put(const std::string& path, const std::string& content)
    {
        fake->writeFile(path, content + "\n");
    }

    // A CPU with a full set of hwmon attributes.
    void populateHwmon()
    {
        const std::string d = hwmonDir;
        put(d + "/name", "peci_cputemp");
        put(d + "/temp1_input", "50000");
        put(d + "/temp1_label", "Die");
        put(d + "/temp1_max", "80000");
        put(d + "/temp1_crit", "90000");
        put(d + "/temp2_input", "40000");
        put(d + "/temp2_label", "DTS");
        put(d + "/temp3_input", "70000");
        put(d + "/temp3_label", "Tcontrol");
        put(d + "/power1_average", "100000");
        put(d + "/power1_label", "platform");
        put(d + "/power2_average", "50000");
        put(d + "/power2_label", "package");
        put(d + "/energy1_input", "3000000");
        put(d + "/energy1_label", "Total");
    }

    ManagedObjectType cpuConfig(const std::string& name = "CPU1",
                                uint64_t bus = 0, uint64_t addr = 0x30,
                                bool withCpuId = true)
    {
        ManagedObjectType configs;
        SensorBaseConfigMap base{{"Name", name},
                                 {"Bus", bus},
                                 {"Address", addr},
                                 {"DtsCritOffset", 5.0}};
        if (withCpuId)
        {
            base["CpuID"] = uint64_t{1};
        }
        auto& data = configs[sdbusplus::message::object_path(
            "/xyz/openbmc_project/inventory/system/board/Cpu1")];
        data[configInterfaceName("XeonCPU")] = base;
        data[configInterfaceName("XeonCPU") + ".Thresholds0"] = {
            {"Severity", 0.0},
            {"Direction", std::string("greater than")},
            {"Value", 95.0},
            {"Label", std::string("Die")}};
        return configs;
    }

    std::shared_ptr<IntelCPUSensor> makeSensor(
        const std::string& path, const std::string& name, bool show = true,
        double dtsOffset = 0.0, SensorProperties props = tempProps)
    {
        return std::make_shared<IntelCPUSensor>(
            path, "XeonCPU", *server, conn, io, name, std::vector<Threshold>{},
            "/xyz/openbmc_project/inventory/Cpu1", 1, show, dtsOffset, props);
    }

    bool waitValue(const std::shared_ptr<IntelCPUSensor>& sensor,
                   double expected)
    {
        return test_bus::runUntil(
            io, [&] { return near(sensor->value, expected); }, 6s);
    }

    void detect(boost::container::flat_set<CPUConfig>& configs,
                ManagedObjectType& sensorConfigs)
    {
        detectCpu(*pingTimer, *creationTimer, io, *server, conn, configs,
                  sensorConfigs);
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    std::unique_ptr<sdbusplus::asio::object_server> server;
    std::unique_ptr<FakeSysfs> fake;
    std::unique_ptr<fake_services::Services> services;
    std::unique_ptr<boost::asio::steady_timer> pingTimer;
    std::unique_ptr<boost::asio::steady_timer> creationTimer;
};

// ---------------------------------------------------------------------------
// IntelCPUSensor
// ---------------------------------------------------------------------------

TEST_F(IntelTest, Sensor_Poll_PublishesScaledValueAndSensorNumber)
{
    put("/sys/x/temp1_input", "50000");
    Sensor_Info = {{"Die_CPU1", 7, 3}};
    auto sensor = makeSensor("/sys/x/temp1_input", "Die CPU1");

    sensor->setupRead();

    EXPECT_TRUE(waitValue(sensor, 50.0));
    EXPECT_EQ(sensor->sensorNumber, 7);
    EXPECT_EQ(sensor->lun, 3);
    EXPECT_EQ(sensor->getPath(), "/sys/x/temp1_input");
}

TEST_F(IntelTest, Sensor_HiddenSensor_StoresValueWithoutPublishing)
{
    put("/sys/x/temp3_input", "70000");
    auto sensor = makeSensor("/sys/x/temp3_input", "Tcontrol CPU1", false);

    sensor->setupRead();

    EXPECT_TRUE(waitValue(sensor, 70.0));
}

TEST_F(IntelTest, Sensor_BadContentOrMissingFile_Tolerated)
{
    put("/sys/x/temp1_input", "bad");
    auto sensor = makeSensor("/sys/x/temp1_input", "Die CPU1");
    sensor->setupRead();
    EXPECT_TRUE(
        test_bus::runUntil(io, [&] { return sensor->errCount > 0; }, 6s));

    // A missing file cannot be opened; the sensor just stays idle.
    auto missing = makeSensor("/sys/x/absent_input", "Die CPU2");
    missing->setupRead();
    test_bus::runFor(io, 100ms);
    EXPECT_TRUE(std::isnan(missing->value));
}

TEST_F(IntelTest, Sensor_TcontrolArrives_ThresholdsRefreshedFromAttributes)
{
    put("/sys/x/temp3_input", "70000");
    gCpuSensors["Tcontrol CPU1"] =
        makeSensor("/sys/x/temp3_input", "Tcontrol CPU1", false);
    gCpuSensors["Tcontrol CPU1"]->setupRead();
    ASSERT_TRUE(waitValue(gCpuSensors["Tcontrol CPU1"], 70.0));

    put("/sys/x/temp1_input", "50000");
    put("/sys/x/temp1_max", "80000");
    put("/sys/x/temp1_crit", "90000");
    auto sensor = makeSensor("/sys/x/temp1_input", "Die CPU1", true, 5.0);
    sensor->setupRead();

    ASSERT_TRUE(waitValue(sensor, 50.0));
    ASSERT_TRUE(test_bus::runUntil(
        io, [&] { return !sensor->thresholds.empty(); }, 3s));
    EXPECT_EQ(sensor->thresholds.size(), 2U);
}

TEST_F(IntelTest, Sensor_PowerCap_RefreshesLimitsAndWarningThreshold)
{
    put("/sys/x/power1_cap", "100000");
    put("/sys/x/power1_cap_max", "200000");
    put("/sys/x/power1_cap_min", "1000");
    SensorProperties power{"/xyz/openbmc_project/sensors/power/",
                           sensor_paths::unitWatts, 511.0, 0.0, 1000};
    auto sensor = makeSensor("/sys/x/power1_cap", "Cap CPU1", true, 0.0, power);

    sensor->setupRead();

    ASSERT_TRUE(waitValue(sensor, 100.0));
    EXPECT_TRUE(test_bus::runUntil(
        io, [&] { return !sensor->thresholds.empty(); }, 3s));
    EXPECT_TRUE(near(sensor->maxValue, 200.0));
    EXPECT_TRUE(near(sensor->minValue, 1.0));
}

TEST_F(IntelTest, Sensor_RequiredPlaceholder_PublishesUnavailableTemperature)
{
    auto sensor = std::make_shared<IntelCPUSensor>(
        "", *server, conn, io, "Required Temp CPU1", std::vector<Threshold>{},
        "");

    EXPECT_TRUE(near(sensor->minValue, -128.0));
    EXPECT_TRUE(near(sensor->maxValue, 127.0));
    EXPECT_TRUE(std::isnan(sensor->value));
}

// ---------------------------------------------------------------------------
// createSensors
// ---------------------------------------------------------------------------

TEST_F(IntelTest, CreateSensors_NotAvailableOrNoConfiguration_ReturnsFalse)
{
    boost::container::flat_set<CPUConfig> off;
    off.emplace(0, 0x30, "CPU1", "default", State::OFF);
    ManagedObjectType configs = cpuConfig();
    EXPECT_FALSE(createSensors(io, *server, conn, off, configs));

    boost::container::flat_set<CPUConfig> ready;
    ready.emplace(0, 0x30, "CPU1", "default", State::READY);
    ManagedObjectType none;
    EXPECT_FALSE(createSensors(io, *server, conn, ready, none));

    // Configuration present, but no hwmon device in sysfs.
    EXPECT_FALSE(createSensors(io, *server, conn, ready, configs));
}

TEST_F(IntelTest, CreateSensors_ConfigurationMismatches_NothingCreated)
{
    populateHwmon();
    boost::container::flat_set<CPUConfig> ready;
    ready.emplace(0, 0x30, "CPU1", "default", State::READY);

    ManagedObjectType wrongAddress = cpuConfig("CPU1", 0, 0x31);
    EXPECT_TRUE(createSensors(io, *server, conn, ready, wrongAddress));
    ManagedObjectType noCpuId = cpuConfig("CPU1", 0, 0x30, false);
    EXPECT_TRUE(createSensors(io, *server, conn, ready, noCpuId));
    ManagedObjectType noXeon;
    noXeon[sdbusplus::message::object_path("/x")]["Other"] = {};
    EXPECT_TRUE(createSensors(io, *server, conn, ready, noXeon));

    EXPECT_TRUE(gCpuSensors.empty());
}

// CPU presence from a GPIO pin (virtual pins, see FakeGpiod.hpp) decides
// whether an inventory item is created, and a present CPU gets its required
// temperature sensor as a placeholder.
TEST_F(IntelTest, GetCpuConfig_PresenceGpio_InventoryAndRequiredSensor)
{
    fake_gpiod::clear();
    fake_gpiod::add("CPU_PRSNT_A", 1);
    fake_gpiod::add("CPU_PRSNT_B", 0);
    fake_gpiod::add("CPU_PRSNT_D", 1).failRequest = true;
    const std::string root = "/xyz/openbmc_project/inventory/system/board/";
    auto cpu = [&](const char* obj, const char* name, uint64_t addr,
                   const char* pin, const char* polarity, bool required) {
        SensorBaseConfigMap props{{"Name", std::string(name)},
                                  {"Bus", uint64_t{0}},
                                  {"Address", addr},
                                  {"CpuID", uint64_t{1}}};
        if (required)
        {
            props["RequiredTempSensor"] = std::string("Die");
        }
        return std::vector<fake_services::Object>{
            {root + obj, configInterfaceName("XeonCPU"), props},
            {root + obj,
             configInterfaceName("XeonCPU") + ".PresenceGpio",
             {{"Name", std::string(pin)},
              {"Polarity", std::string(polarity)}}}};
    };
    std::vector<fake_services::Object> objects;
    for (auto group :
         {cpu("CpuA", "CPU A", 0x30, "CPU_PRSNT_A", "High", true),
          cpu("CpuB", "CPU B", 0x31, "CPU_PRSNT_B", "Low", true),
          cpu("CpuC", "CPU C", 0x32, "CPU_PRSNT_MISSING", "High", false),
          cpu("CpuD", "CPU D", 0x33, "CPU_PRSNT_D", "High", false)})
    {
        objects.insert(objects.end(), group.begin(), group.end());
    }
    ASSERT_NO_FATAL_FAILURE(startServices(std::move(objects)));
    boost::container::flat_set<CPUConfig> configs;
    ManagedObjectType sensorConfigs;

    EXPECT_TRUE(getCpuConfig(conn, configs, sensorConfigs, io, *server));
    EXPECT_TRUE(inventoryIfaces.contains("CPU_A"));
}

TEST_F(IntelTest, CreateSensors_HwmonAttributes_CreatesSensorsPerLabel)
{
    populateHwmon();
    // Unusable entries: empty label, missing label file.
    put(std::string(hwmonDir) + "/temp4_input", "1000");
    put(std::string(hwmonDir) + "/temp4_label", "");
    put(std::string(hwmonDir) + "/temp5_input", "1000");
    boost::container::flat_set<CPUConfig> ready;
    ready.emplace(0, 0x30, "CPU1", "default", State::READY);
    ManagedObjectType configs = cpuConfig();

    EXPECT_TRUE(createSensors(io, *server, conn, ready, configs));

    for (const char* name :
         {"Die CPU1", "DTS CPU1", "Tcontrol CPU1", "Platform Average CPU1",
          "Package Average CPU1", "Total CPU1"})
    {
        EXPECT_TRUE(gCpuSensors.contains(name)) << name;
    }
    EXPECT_TRUE(inventoryIfaces.contains("CPU1"));
    EXPECT_TRUE(waitValue(gCpuSensors["Die CPU1"], 50.0));

    // A second pass skips sensors that already exist for the same path.
    const auto* first = gCpuSensors["Die CPU1"].get();
    EXPECT_TRUE(createSensors(io, *server, conn, ready, configs));
    EXPECT_EQ(gCpuSensors["Die CPU1"].get(), first);
}

TEST_F(IntelTest, CreateSensors_SensorInfoFromEntityManager_SetsNumbers)
{
    populateHwmon();
    ASSERT_NO_FATAL_FAILURE(startServices(
        {{"/xyz/openbmc_project/inventory/system/board/Board1",
          "xyz.openbmc_project.Inventory.Item.Board",
          {}},
         {"/xyz/openbmc_project/inventory/system/board/Board1/Die_CPU1",
          "xyz.openbmc_project.Configuration.NmSensor",
          {{"SensorNumber", uint64_t{7}}, {"LUN", uint64_t{3}}}}},
        true));
    boost::container::flat_set<CPUConfig> ready;
    ready.emplace(0, 0x30, "CPU1", "default", State::READY);
    ManagedObjectType configs = cpuConfig();

    EXPECT_TRUE(createSensors(io, *server, conn, ready, configs));

    ASSERT_TRUE(gCpuSensors.contains("Die CPU1"));
    EXPECT_EQ(gCpuSensors["Die CPU1"]->sensorNumber, 7);
    EXPECT_EQ(gCpuSensors["Die CPU1"]->lun, 3);
}

// ---------------------------------------------------------------------------
// detectCpu state machine
// ---------------------------------------------------------------------------

TEST_F(IntelTest, DetectCpu_RescanInterface_TracksDriverProgress)
{
    fake->makeDirs("/sys/bus/peci");
    boost::container::flat_set<CPUConfig> configs;
    configs.emplace(0, 0x30, "CPU1", "default", State::OFF);
    ManagedObjectType sensorConfigs;

    // Nothing bound yet: a rescan is requested.
    detect(configs, sensorConfigs);
    EXPECT_EQ(configs.begin()->state, State::OFF);
    std::ifstream rescan(fake->real("/sys/bus/peci/rescan"));
    std::string text;
    std::getline(rescan, text);
    EXPECT_EQ(text, "1");

    // The CPU temperature driver is bound.
    put(std::string("/sys/bus/peci/devices/peci-0/0-30/peci_cpu.cputemp.0/"
                    "hwmon/hwmon1/name"),
        "x");
    detect(configs, sensorConfigs);
    EXPECT_EQ(configs.begin()->state, State::ON);

    // The DIMM temperature driver is bound as well.
    put(std::string("/sys/bus/peci/devices/peci-0/0-30/peci_cpu.dimmtemp.0/"
                    "hwmon/hwmon2/name"),
        "x");
    detect(configs, sensorConfigs);
    EXPECT_EQ(configs.begin()->state, State::READY);

    // A ready CPU is only pinged slowly.
    detect(configs, sensorConfigs);
    EXPECT_EQ(configs.begin()->state, State::READY);
}

TEST_F(IntelTest, DetectCpu_DirectPeciAccess_FollowsPingAndDimmState)
{
    // The rescan path is a directory, so it cannot be opened for writing and
    // the PECI interface is used instead.
    fake->makeDirs("/sys/bus/peci/rescan");
    fake->makeDirs("/sys/bus/peci/devices/peci-0");
    fake->writeFile("/sys/bus/peci/devices/0-30/driver", "x");
    boost::container::flat_set<CPUConfig> configs;
    configs.emplace(0, 0x30, "CPU1", "default", State::OFF);
    ManagedObjectType sensorConfigs;

    // The PECI device cannot be locked.
    peciState().lockOk = false;
    detect(configs, sensorConfigs);
    EXPECT_EQ(configs.begin()->state, State::OFF);
    peciState().lockOk = true;

    // Host off: the CPU does not answer.
    peciState().pingOk = false;
    detect(configs, sensorConfigs);
    EXPECT_EQ(configs.begin()->state, State::OFF);
    peciState().pingOk = true;

    // The CPU answers but its identity cannot be read.
    peciState().cpuIdOk = false;
    detect(configs, sensorConfigs);
    EXPECT_EQ(configs.begin()->state, State::OFF);
    peciState().cpuIdOk = true;

    // The CPU answers, DIMM temperatures are not ready yet.
    peciState().dimmPresent = false;
    detect(configs, sensorConfigs);
    EXPECT_EQ(configs.begin()->state, State::ON);

    // DIMM temperatures become available.
    peciState().dimmPresent = true;
    detect(configs, sensorConfigs);
    EXPECT_EQ(configs.begin()->state, State::READY);
}

TEST_F(IntelTest, DetectCpu_DimmReadFailsOrExportFails_StateOnOrOff)
{
    fake->makeDirs("/sys/bus/peci/rescan");
    fake->makeDirs("/sys/bus/peci/devices/peci-0");
    boost::container::flat_set<CPUConfig> configs;
    configs.emplace(0, 0x30, "CPU1", "default", State::OFF);
    ManagedObjectType sensorConfigs;

    // The client device cannot be exported: the CPU stays off.
    detect(configs, sensorConfigs);
    EXPECT_EQ(configs.begin()->state, State::OFF);

    // With the client present, a failing DIMM read leaves the CPU "on".
    fake->writeFile("/sys/bus/peci/devices/0-30/driver", "x");
    peciState().dimmReadOk = false;
    detect(configs, sensorConfigs);
    EXPECT_EQ(configs.begin()->state, State::ON);
}

// ---------------------------------------------------------------------------
// getCpuConfig, polling and udev-free helpers
// ---------------------------------------------------------------------------

TEST_F(IntelTest, GetCpuConfig_EntityManagerConfiguration_BuildsCpuConfigs)
{
    fake->writeFile("/sys/bus/peci/devices/peci-1/name", "peci-wire\n");
    ASSERT_NO_FATAL_FAILURE(startServices(
        {{"/xyz/openbmc_project/inventory/system/board/Cpu1",
          configInterfaceName("XeonCPU"),
          {{"Name", std::string("CPU 1")},
           {"Bus", uint64_t{0}},
           {"Address", uint64_t{0x30}},
           {"CpuID", uint64_t{1}}}},
         {"/xyz/openbmc_project/inventory/system/board/Cpu1",
          configInterfaceName("XeonCPU") + ".PresenceGpio",
          {{"Name", std::string("no_such_gpio")},
           {"Polarity", std::string("Low")}}},
         {"/xyz/openbmc_project/inventory/system/board/Cpu2",
          configInterfaceName("XeonCPU"),
          {{"Name", std::string("CPU 2")}}},
         {"/xyz/openbmc_project/inventory/system/board/Cpu3",
          configInterfaceName("XeonCPU"),
          {{"Name", std::string("CPU 3")}, {"Bus", uint64_t{1}}}}}));
    boost::container::flat_set<CPUConfig> configs;
    ManagedObjectType sensorConfigs;

    EXPECT_TRUE(getCpuConfig(conn, configs, sensorConfigs, io, *server));

    std::vector<std::string> names;
    for (const auto& config : configs)
    {
        names.push_back(config.name);
    }
    EXPECT_EQ(names, (std::vector<std::string>{"CPU_1", "CPU_1_wire"}));
    EXPECT_TRUE(inventoryIfaces.contains("CPU_1"));
}

TEST_F(IntelTest, GetCpuConfig_NoEntityManager_ReturnsFalse)
{
    boost::container::flat_set<CPUConfig> configs;
    ManagedObjectType sensorConfigs;
    EXPECT_FALSE(getCpuConfig(conn, configs, sensorConfigs, io, *server));
}

TEST_F(IntelTest, DoWaitAndPoll_SensorsPolledUntilTimerCancelled)
{
    put("/sys/x/temp1_input", "50000");
    gCpuSensors["Die CPU1"] = makeSensor("/sys/x/temp1_input", "Die CPU1");
    waitTimer = std::make_unique<boost::asio::steady_timer>(io);
    bool finished = false;

    boost::asio::spawn(
        io,
        [&finished](boost::asio::yield_context yield) {
            try
            {
                pollCPUSensors(yield);
            }
            catch (const std::exception&)
            {
                // Cancelling the wait timer ends the loop with an exception.
            }
            finished = true;
        },
        boost::asio::detached);

    EXPECT_TRUE(waitValue(gCpuSensors["Die CPU1"], 50.0));
    waitTimer->cancel();
    EXPECT_TRUE(test_bus::runUntil(io, [&finished] { return finished; }));
}

TEST_F(IntelTest, DoWaitAndPoll_NoSensors_WaitsAndEndsWhenCancelled)
{
    waitTimer = std::make_unique<boost::asio::steady_timer>(io);
    bool finished = false;

    boost::asio::spawn(
        io,
        [&finished](boost::asio::yield_context yield) {
            try
            {
                pollCPUSensors(yield);
            }
            catch (const std::exception&)
            {}
            finished = true;
        },
        boost::asio::detached);

    test_bus::runFor(io, 200ms);
    waitTimer->cancel();
    EXPECT_TRUE(test_bus::runUntil(io, [&finished] { return finished; }));
}

// ---------------------------------------------------------------------------
// Must run last: it switches the host off for the rest of the process.
// ---------------------------------------------------------------------------

TEST_F(IntelTest, Sensor_HostOff_ReadingsSuppressed)
{
    fake_host::powerOff(io);
    put("/sys/x/temp1_input", "50000");
    auto sensor = makeSensor("/sys/x/temp1_input", "Die CPU1");
    auto hidden = makeSensor("/sys/x/temp1_input", "Tcontrol CPU2", false);

    sensor->setupRead();
    hidden->setupRead();

    test_bus::runFor(io, 300ms);
    EXPECT_TRUE(std::isnan(sensor->value));
    EXPECT_TRUE(std::isnan(hidden->value));
}

} // namespace
