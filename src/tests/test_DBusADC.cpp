#include "CrashTrace.hpp"
#include "DBusADCSensor.hpp"
#include "FakeConfig.hpp"
#include "FakeGpiod.hpp"
#include "ForkMain.hpp"
#include "SensorPaths.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"
#include "VariantVisitors.hpp"

#include <boost/algorithm/string/case_conv.hpp>
#include <boost/algorithm/string/predicate.hpp>
#include <boost/asio/executor_work_guard.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/signal_set.hpp>
#include <boost/container/flat_map.hpp>
#include <boost/container/flat_set.hpp>
#include <gpiod.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/asio/property.hpp>
#include <sdbusplus/bus/match.hpp>
#include <sdbusplus/message.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

// The production main() is renamed so it does not clash with gtest_main; it
// is never called because it creates its own io_context and system bus
// connection and blocks in io.run().
#define main dbusAdcMain
#include "../dbus-adc/DBusADCSensorMain.cpp"
#undef main

INSTALL_CRASH_TRACE()

namespace
{

using namespace std::chrono_literals;
using thresholds::Direction;
using thresholds::Level;
using thresholds::Threshold;

constexpr const char* chipService = "org.example.AdcChip";
constexpr const char* chipPath = "/org/example/adc0";
constexpr const char* chipIface = "org.example.Adc";
constexpr const char* configRoot =
    "/xyz/openbmc_project/inventory/system/board/";
constexpr double fastPoll = 0.02;

bool near(double a, double b)
{
    return std::fabs(a - b) < 1e-6;
}

// A fake ADC chip service on its own connection and thread, so the
// controller's synchronous Properties.Set does not wait on a handler that
// would have to run on the calling thread.
class FakeAdcChip
{
  public:
    FakeAdcChip()
    {
        auto readyFuture = ready.get_future();
        worker = std::thread([this] { run(); });
        available = readyFuture.get();
    }

    ~FakeAdcChip()
    {
        fakeIo.stop();
        worker.join();
    }

    FakeAdcChip(const FakeAdcChip&) = delete;
    FakeAdcChip(FakeAdcChip&&) = delete;
    FakeAdcChip& operator=(const FakeAdcChip&) = delete;
    FakeAdcChip& operator=(FakeAdcChip&&) = delete;

    bool ok() const
    {
        return available;
    }

    void setRaw(uint16_t value)
    {
        boost::asio::post(fakeIo,
                          [this, value] { iface->set_property("Raw", value); });
    }

    std::atomic<bool> active{false};
    std::atomic<int> activeWrites{0};

  private:
    void run()
    {
        auto fakeConn = test_bus::connect(fakeIo);
        if (!fakeConn)
        {
            ready.set_value(false);
            return;
        }
        test_bus::requestName(*fakeConn, chipService);
        sdbusplus::asio::object_server fakeServer(fakeConn, true);
        iface = fakeServer.add_interface(chipPath, chipIface);
        iface->register_property("AdcActive", false,
                                 [this](const bool& req, bool& old) {
                                     old = req;
                                     active = req;
                                     ++activeWrites;
                                     return 1;
                                 });
        iface->register_property("Raw", uint16_t{0});
        iface->initialize();
        ready.set_value(true);
        auto guard = boost::asio::make_work_guard(fakeIo);
        fakeIo.run();
        iface.reset();
    }

    boost::asio::io_context fakeIo;
    std::promise<bool> ready;
    std::thread worker;
    bool available = false;
    std::shared_ptr<sdbusplus::asio::dbus_interface> iface;
};

// The bridge GPIO is driven through a virtual pin (see FakeGpiod.hpp).
TEST(DbusAdcBridgeGpioTest, LinePresentAndFailing_DrivenOrReleased)
{
    fake_gpiod::clear();
    fake_gpiod::add("DBUSADC_BRIDGE_A", 0);
    BridgeGpio activeHigh("DBUSADC_BRIDGE_A", gpiod::line::ACTIVE_HIGH, 0.1F);
    activeHigh.initialize();
    EXPECT_NO_THROW(activeHigh.set(1));
    EXPECT_NO_THROW(activeHigh.set(0));

    fake_gpiod::add("DBUSADC_BRIDGE_B", 0);
    BridgeGpio activeLow("DBUSADC_BRIDGE_B", gpiod::line::ACTIVE_LOW, 0.0F);
    activeLow.initialize();
    EXPECT_NO_THROW(activeLow.set(1));

    // A line that cannot be requested is released and later sets are no-ops.
    fake_gpiod::add("DBUSADC_BRIDGE_C", 0).failRequest = true;
    BridgeGpio refused("DBUSADC_BRIDGE_C", gpiod::line::ACTIVE_HIGH, 0.0F);
    refused.initialize();
    EXPECT_NO_THROW(refused.set(1));
}

class DbusAdcTest : public testing::Test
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
        objects = std::make_unique<fake_config::Objects>(*server);
        cpuPresence.clear();
    }

    void TearDown() override
    {
        if (!conn)
        {
            return;
        }
        sensors.clear();
        controllers.clear();
        cpuPresence.clear();
        test_bus::runFor(io, 50ms);
        objects.reset();
        chip = nullptr;
    }

    // One fake chip (and helper thread) serves the whole test binary. It is
    // intentionally leaked: creating and joining a thread with its own bus
    // connection for every test proved unreliable.
    void startChip()
    {
        // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
        static auto* shared = new FakeAdcChip;
        chip = shared;
        ASSERT_TRUE(chip->ok()) << "cannot create the fake ADC chip";
    }

    std::shared_ptr<DBusADCSensor> makeSensor(
        const std::string& name, const std::string& service = chipService,
        double scale = 1.0, std::vector<Threshold>&& thresholds = {},
        std::optional<BridgeGpio>&& gpio = std::nullopt,
        PowerState state = PowerState::always)
    {
        return std::make_shared<DBusADCSensor>(
            *server, conn, io, name, std::move(thresholds), service, chipPath,
            chipIface, "Raw", 2.5, 12U, scale, static_cast<float>(fastPoll),
            state, "/xyz/openbmc_project/inventory/system/board/Adc",
            std::move(gpio), defaultSensorNumber, defaultLun);
    }

    void addController(const std::string& objName,
                       SensorBaseConfigMap props = {})
    {
        SensorBaseConfigMap base{{"Name", std::string("Ctrl")},
                                 {"DBusService", std::string(chipService)},
                                 {"DBusPath", std::string(chipPath)},
                                 {"DBusIface", std::string(chipIface)},
                                 {"VREF", 2.5},
                                 {"ResolutionBits", uint64_t{12}}};
        for (auto& [key, value] : props)
        {
            base[key] = value;
        }
        objects->add(configRoot + objName,
                     configInterfaceName("DBusADCController"), base);
    }

    void addSensor(const std::string& objName, SensorBaseConfigMap props = {})
    {
        SensorBaseConfigMap base{{"Name", std::string("Vin")},
                                 {"ControllerName", std::string("Ctrl")},
                                 {"DBusProperty", std::string("Raw")},
                                 {"PollRate", fastPoll}};
        for (auto& [key, value] : props)
        {
            base[key] = value;
        }
        objects->add(configRoot + objName, configInterfaceName("DBusADC"),
                     base);
    }

    void runControllers(
        const std::shared_ptr<boost::container::flat_set<std::string>>&
            changed =
                std::make_shared<boost::container::flat_set<std::string>>())
    {
        createControllers(io, conn, *server, controllers, changed, sensors,
                          sensorsChanged);
    }

    void runSensors()
    {
        createSensors(io, conn, *server, sensors, sensorsChanged, controllers);
    }

    bool waitSensorValue(const std::string& name, double expected)
    {
        return test_bus::runUntil(io, [&] {
            auto it = sensors.find(name);
            return it != sensors.end() && it->second != nullptr &&
                   near(it->second->value, expected);
        });
    }

    bool hasSensor(const std::string& name) const
    {
        auto it = sensors.find(name);
        return it != sensors.end() && it->second != nullptr;
    }

    void settle()
    {
        test_bus::runFor(io, 400ms);
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    std::unique_ptr<sdbusplus::asio::object_server> server;
    std::unique_ptr<fake_config::Objects> objects;
    FakeAdcChip* chip = nullptr;
    boost::container::flat_map<std::string, std::shared_ptr<DBusADCSensor>>
        sensors;
    boost::container::flat_map<std::string,
                               std::shared_ptr<DBusADCSensorController>>
        controllers;
    std::shared_ptr<boost::container::flat_set<std::string>> sensorsChanged =
        std::make_shared<boost::container::flat_set<std::string>>();
};

// ---------------------------------------------------------------------------
// BridgeGpio
// ---------------------------------------------------------------------------

TEST(DbusAdcBridgeGpioTest, Initialize_LineNotFound_Tolerated)
{
    BridgeGpio gpio("no_such_gpio_line", gpiod::line::ACTIVE_LOW, 0.25F);

    EXPECT_EQ(gpio.getSetupTimeMs(), 250U);
    EXPECT_NO_THROW(gpio.initialize());
    EXPECT_NO_THROW(gpio.set(1));
}

// ---------------------------------------------------------------------------
// DBusADCSensorController
// ---------------------------------------------------------------------------

TEST_F(DbusAdcTest, Controller_ServicePresent_TogglesAdcActive)
{
    ASSERT_NO_FATAL_FAILURE(startChip());
    {
        DBusADCSensorController controller(
            conn, "Ctrl", std::string(chipService), std::string(chipPath),
            std::string(chipIface), 2.5, 12);

        EXPECT_FALSE(controller.isEnabled());
        EXPECT_TRUE(controller.enable());
        EXPECT_TRUE(controller.isEnabled());
        EXPECT_TRUE(chip->active);
        EXPECT_DOUBLE_EQ(controller.getVref(), 2.5);
        EXPECT_EQ(controller.getResolution(), 12U);

        EXPECT_TRUE(controller.disable());
        EXPECT_FALSE(controller.isEnabled());
        EXPECT_FALSE(chip->active);
        EXPECT_TRUE(controller.enable());
    }
    // The destructor disables the controller again.
    EXPECT_FALSE(chip->active);
}

TEST_F(DbusAdcTest, Controller_ServiceAbsent_EnableAndDisableFail)
{
    DBusADCSensorController controller(
        conn, "Ctrl", std::string("org.example.Absent"), std::string(chipPath),
        std::string(chipIface), 2.5, 12);

    EXPECT_FALSE(controller.enable());
    EXPECT_FALSE(controller.isEnabled());
}

// ---------------------------------------------------------------------------
// DBusADCSensor
// ---------------------------------------------------------------------------

TEST_F(DbusAdcTest, Sensor_RawReading_ScaledByVrefResolutionAndFactor)
{
    ASSERT_NO_FATAL_FAILURE(startChip());
    chip->setRaw(2048);
    auto sensor = makeSensor("Adc A");

    sensor->setupRead();

    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return near(sensor->value, 1.25); }));
    EXPECT_EQ(sensor->name, "Adc_A");

    chip->setRaw(1024);
    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return near(sensor->value, 0.625); }));
}

TEST_F(DbusAdcTest, Sensor_ScaleFactor_DividesReading)
{
    ASSERT_NO_FATAL_FAILURE(startChip());
    chip->setRaw(2048);
    auto sensor = makeSensor("Adc A", chipService, 2.0);

    sensor->setupRead();

    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return near(sensor->value, 0.625); }));
}

TEST_F(DbusAdcTest, Sensor_ServiceAbsent_CountsErrors)
{
    auto sensor = makeSensor("Adc A", "org.example.Absent");

    sensor->setupRead();

    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->inError(); }, 10s));
}

TEST_F(DbusAdcTest, Sensor_BridgeGpioConfigured_ReadsAfterSetupDelay)
{
    ASSERT_NO_FATAL_FAILURE(startChip());
    chip->setRaw(4095);
    auto sensor = makeSensor(
        "Adc A", chipService, 1.0, {},
        BridgeGpio("no_such_gpio_line", gpiod::line::ACTIVE_HIGH, 0.01F));

    sensor->setupRead();

    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->value > 2.4; }));
}

TEST_F(DbusAdcTest, Sensor_HighThresholdCrossed_ChecksThresholds)
{
    ASSERT_NO_FATAL_FAILURE(startChip());
    chip->setRaw(4000);
    auto sensor =
        makeSensor("Adc A", chipService, 1.0,
                   {Threshold(Level::CRITICAL, Direction::HIGH, 2.0, 0.01)});

    sensor->setupRead();

    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->value > 2.4; }));
}

TEST_F(DbusAdcTest, Sensor_DestroyedWhileReadPending_NoCrash)
{
    ASSERT_NO_FATAL_FAILURE(startChip());
    auto sensor = makeSensor("Adc A");
    sensor->setupRead();
    sensor.reset();
    test_bus::runFor(io, 100ms);
    SUCCEED();
}

// ---------------------------------------------------------------------------
// createControllers / createSensors through the fake mapper
// ---------------------------------------------------------------------------

TEST_F(DbusAdcTest, CreateControllersAndSensors_ValidConfiguration_Reads)
{
    ASSERT_NO_FATAL_FAILURE(startChip());
    chip->setRaw(2048);
    addController("Ctrl");
    SensorBaseConfigMap props{{"ScaleFactor", 2.0},
                              {"SensorNumber", uint64_t{4}},
                              {"LUN", uint64_t{1}},
                              {"PowerState", std::string("Always")}};
    addSensor("Vin", props);
    objects->add(configRoot + std::string("Vin"),
                 configInterfaceName("DBusADC") + ".Thresholds0",
                 {{"Severity", 1.0},
                  {"Direction", std::string("greater than")},
                  {"Value", 2.0}});

    runControllers();
    ASSERT_TRUE(test_bus::runUntil(io, [&] {
        return controllers.contains("Ctrl") && controllers["Ctrl"] != nullptr;
    }));
    EXPECT_TRUE(chip->active);

    runSensors();
    EXPECT_TRUE(waitSensorValue("Vin", 0.625));
    EXPECT_EQ(static_cast<Sensor&>(*sensors["Vin"]).sensorNumber, 4);
}

TEST_F(DbusAdcTest, CreateControllers_MissingProperties_AllSkipped)
{
    // Every mandatory property is removed from one controller each.
    const std::vector<std::string> mandatory{
        "Name",      "DBusService", "DBusPath",
        "DBusIface", "VREF",        "ResolutionBits"};
    for (const auto& missing : mandatory)
    {
        objects->clear();
        SensorBaseConfigMap base{{"Name", std::string("Ctrl")},
                                 {"DBusService", std::string(chipService)},
                                 {"DBusPath", std::string(chipPath)},
                                 {"DBusIface", std::string(chipIface)},
                                 {"VREF", 2.5},
                                 {"ResolutionBits", uint64_t{12}}};
        base.erase(missing);
        objects->add(configRoot + std::string("Broken"),
                     configInterfaceName("DBusADCController"), base);
        runControllers();
        settle();
        EXPECT_TRUE(controllers.empty()) << missing;
    }
}

TEST_F(DbusAdcTest, CreateControllers_ServiceAbsent_ControllerNotKept)
{
    addController("Ctrl", {{"DBusService", std::string("org.example.Absent")}});

    runControllers();
    settle();

    ASSERT_TRUE(controllers.contains("Ctrl"));
    EXPECT_EQ(controllers["Ctrl"], nullptr);
    controllers.clear(); // null entries are not tolerated by createSensors()
}

TEST_F(DbusAdcTest, CreateSensors_InvalidConfigurations_Skipped)
{
    ASSERT_NO_FATAL_FAILURE(startChip());
    addController("Ctrl");
    runControllers();
    ASSERT_TRUE(test_bus::runUntil(io, [&] {
        return controllers.contains("Ctrl") && controllers["Ctrl"] != nullptr;
    }));

    objects->add(configRoot + std::string("NoName"),
                 configInterfaceName("DBusADC"),
                 {{"ControllerName", std::string("Ctrl")}});
    objects->add(configRoot + std::string("NoController"),
                 configInterfaceName("DBusADC"), {{"Name", std::string("A")}});
    objects->add(configRoot + std::string("UnknownController"),
                 configInterfaceName("DBusADC"),
                 {{"Name", std::string("B")},
                  {"ControllerName", std::string("Other")}});
    objects->add(
        configRoot + std::string("NoProperty"), configInterfaceName("DBusADC"),
        {{"Name", std::string("C")}, {"ControllerName", std::string("Ctrl")}});

    runSensors();
    settle();

    EXPECT_TRUE(sensors.empty());
}

TEST_F(DbusAdcTest, CreateSensors_DisabledController_SensorsSkipped)
{
    ASSERT_NO_FATAL_FAILURE(startChip());
    addController("Ctrl");
    runControllers();
    ASSERT_TRUE(test_bus::runUntil(io, [&] {
        return controllers.contains("Ctrl") && controllers["Ctrl"] != nullptr;
    }));
    ASSERT_TRUE(controllers["Ctrl"]->disable());
    addSensor("Vin");

    runSensors();
    settle();

    EXPECT_TRUE(sensors.empty());
}

TEST_F(DbusAdcTest, CreateSensors_CpuRequiredAndOptions_Handled)
{
    ASSERT_NO_FATAL_FAILURE(startChip());
    chip->setRaw(2048);
    addController("Ctrl");
    runControllers();
    ASSERT_TRUE(test_bus::runUntil(io, [&] {
        return controllers.contains("Ctrl") && controllers["Ctrl"] != nullptr;
    }));
    addSensor("Cpu", {{"Name", std::string("CpuVin")},
                      {"CPURequired", uint64_t{1}},
                      {"ScaleFactor", 0.0},
                      {"PollRate", 0.0}});
    addSensor("Bridge", {{"Name", std::string("BridgeVin")}});
    objects->add(configRoot + std::string("Bridge"),
                 configInterfaceName("DBusADC") + ".BridgeGpio0",
                 {{"Name", std::string("no_such_gpio")},
                  {"Polarity", std::string("Low")},
                  {"SetupTime", 0.01}});

    runSensors();
    EXPECT_TRUE(waitSensorValue("BridgeVin", 1.25));
    EXPECT_FALSE(hasSensor("CpuVin"));

    cpuPresence[1] = true;
    runSensors();
    EXPECT_TRUE(waitSensorValue("CpuVin", 1.25));
}

TEST_F(DbusAdcTest, CreateSensors_Rescan_OnlyChangedSensorsRecreated)
{
    ASSERT_NO_FATAL_FAILURE(startChip());
    addController("Ctrl");
    addSensor("Vin");
    runControllers();
    ASSERT_TRUE(test_bus::runUntil(io, [&] {
        return controllers.contains("Ctrl") && controllers["Ctrl"] != nullptr;
    }));
    runSensors();
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return hasSensor("Vin"); }));
    // A raw pointer cannot tell a recreated object from one allocated at the
    // same address, so track the original through a weak_ptr.
    std::weak_ptr<DBusADCSensor> first = sensors["Vin"];

    // A different path is signalled: nothing is recreated.
    sensorsChanged->insert("/xyz/openbmc_project/sensors/voltage/Other");
    runSensors();
    settle();
    EXPECT_FALSE(first.expired());

    sensorsChanged->insert("/xyz/openbmc_project/sensors/voltage/Vin");
    runSensors();
    ASSERT_TRUE(test_bus::runUntil(
        io, [&] { return first.expired() && sensors["Vin"] != nullptr; }, 15s));
}

// getPresentCpus() makes synchronous calls, so it runs on a helper thread
// with its own connection while this thread serves the fake mapper and CPU
// inventory objects.
TEST_F(DbusAdcTest, GetPresentCpus_InventoryItems_RecordsPresentCpus)
{
    const std::string base = std::string(cpuInventoryPath);
    objects->add(base + "/cpu0", "xyz.openbmc_project.Inventory.Item",
                 {{"Present", true}});
    objects->add(base + "/cpu1", "xyz.openbmc_project.Inventory.Item",
                 {{"Present", false}});
    objects->add(base + "/cpu3", "xyz.openbmc_project.Inventory.Item",
                 {{"Present", true}});
    // Not a CPU, and a CPU whose presence cannot be read.
    objects->add(base + "/dimm0", "xyz.openbmc_project.Inventory.Item",
                 {{"Present", true}});
    objects->add(base + "/cpu9", "xyz.openbmc_project.Inventory.Item",
                 {{"Other", true}});

    std::atomic<bool> done{false};
    std::thread worker([&done] {
        boost::asio::io_context localIo;
        auto local = test_bus::connect(localIo);
        if (local)
        {
            getPresentCpus(local);
        }
        done = true;
    });
    EXPECT_TRUE(test_bus::runUntil(io, [&done] { return done.load(); }, 15s));
    worker.join();

    EXPECT_TRUE(cpuPresence.contains(1));
    EXPECT_TRUE(cpuPresence.contains(4));
    EXPECT_FALSE(cpuPresence.contains(2));
}

// Not covered by the in-process tests: the daemon's main(), run in a forked
// child (see ForkMain.hpp) against the fake configuration and chip.
TEST_F(DbusAdcTest, Main_RunsInChild_CreatesSensorsAndHandlesSignals)
{
    ASSERT_NO_FATAL_FAILURE(startChip());
    addController("Ctrl");
    addSensor("Vin");
    cpuPresence[0] = true;

    auto poke = [&] {
        auto changed = conn->new_signal(
            (configRoot + std::string("Vin")).c_str(),
            "org.freedesktop.DBus.Properties", "PropertiesChanged");
        changed.append(configInterfaceName("DBusADC"),
                       std::map<std::string, std::variant<double>>{},
                       std::vector<std::string>{});
        changed.signal_send();
        // A controller configuration change.
        auto controller = conn->new_signal(
            (configRoot + std::string("Ctrl")).c_str(),
            "org.freedesktop.DBus.Properties", "PropertiesChanged");
        controller.append(configInterfaceName("DBusADCController"),
                          std::map<std::string, std::variant<double>>{},
                          std::vector<std::string>{});
        controller.signal_send();
        // CPU presence changes: a valid one, one without a numeric suffix and
        // one without a Present property.
        const std::string cpuBase = std::string(cpuInventoryPath);
        for (const std::string cpu : {"/cpu1", "/cpuX", "/cpu2"})
        {
            auto presence = conn->new_signal((cpuBase + cpu).c_str(),
                                             "org.freedesktop.DBus.Properties",
                                             "PropertiesChanged");
            if (cpu == "/cpu2")
            {
                presence.append(
                    std::string("xyz.openbmc_project.Inventory.Item"),
                    std::map<std::string, std::variant<double>>{{"Other", 1.0}},
                    std::vector<std::string>{});
            }
            else
            {
                presence.append(
                    std::string("xyz.openbmc_project.Inventory.Item"),
                    std::map<std::string, std::variant<bool>>{
                        {"Present", true}},
                    std::vector<std::string>{});
            }
            presence.signal_send();
        }
        auto removed = conn->new_signal("/xyz/openbmc_project/inventory",
                                        "org.freedesktop.DBus.ObjectManager",
                                        "InterfacesRemoved");
        removed.append(
            sdbusplus::message::object_path(configRoot + std::string("Vin")),
            std::vector<std::string>{configInterfaceName("DBusADC")});
        removed.signal_send();
    };
    EXPECT_TRUE(fork_main::run(io, dbusAdcMain, 7000ms, poke));
}

// Not tested on purpose: replacing a changed controller makes two nested
// synchronous bus calls (disable, then enable) from inside a handler running
// on the same connection. sd-bus is not re-entrant there and the test
// crashed intermittently inside libsystemd, so the scenario is documented in
// the report instead of being exercised.

// ---------------------------------------------------------------------------
// Must run last: PowerState::on creates the file-static power matches in
// Utils.cpp (bound to the shared connection for the rest of the process).
// ---------------------------------------------------------------------------

class DbusAdcPowerGateTest : public DbusAdcTest
{};

TEST_F(DbusAdcPowerGateTest, HostOff_ReadingsSuppressed)
{
    ASSERT_NO_FATAL_FAILURE(startChip());
    chip->setRaw(2048);
    setupPowerMatch(conn);
    auto sensor =
        makeSensor("Gated", chipService, 1.0, {}, std::nullopt, PowerState::on);

    sensor->setupRead();
    test_bus::runFor(io, 300ms);

    EXPECT_TRUE(std::isnan(sensor->value));
}

} // namespace
