#include "../external/ExternalSensor.hpp"
#include "ForkMain.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"
#include "VariantVisitors.hpp"
#include "sensor.hpp"

#include <boost/asio/error.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/container/flat_map.hpp>
#include <boost/container/flat_set.hpp>
#include <boost/system/error_code.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus/match.hpp>
#include <sdbusplus/message.hpp>
#include <sdbusplus/message/native_types.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

// The production sources are compiled into this test TU so that coverage is
// attributed to them and the non-header functions of ExternalSensorMain.cpp
// (updateReaper(), createSensors()) become callable. The production main()
// is renamed so it does not clash with gtest_main; it is never called because
// it creates its own io_context and system bus connection and blocks in
// io.run().
#include "../external/ExternalSensor.cpp"
// Renaming main() drops its implicit "return 0", so -Wreturn-type is
// silenced for the included production file only.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#define main externalSensorMain
#include "../external/ExternalSensorMain.cpp"
#undef main
#pragma GCC diagnostic pop

namespace
{

using namespace std::chrono_literals;
using thresholds::Direction;
using thresholds::Level;
using thresholds::Threshold;

using SensorMap =
    boost::container::flat_map<std::string, std::shared_ptr<ExternalSensor>>;
using ConfigProps = std::vector<std::pair<std::string, BasicVariantType>>;

constexpr const char* extType = "ExternalSensor";
constexpr const char* extIface =
    "xyz.openbmc_project.Configuration.ExternalSensor";
constexpr const char* extThresholdIface =
    "xyz.openbmc_project.Configuration.ExternalSensor.Thresholds0";
constexpr const char* valueIface = "xyz.openbmc_project.Sensor.Value";
constexpr const char* boardPrefix =
    "/xyz/openbmc_project/inventory/system/board/ExtTest/";
constexpr double nan = std::numeric_limits<double>::quiet_NaN();

// One object_server and fake ObjectMapper for the whole binary, hosted on the
// shared connection; intentionally leaked (see TestBus.hpp).
class ExternalSensorTest : public testing::Test
{
  protected:
    static void SetUpTestSuite()
    {
        if (server != nullptr || !test_bus::sharedConnection())
        {
            return;
        }
        // NOLINTBEGIN(cppcoreguidelines-owning-memory)
        conn = new std::shared_ptr<sdbusplus::asio::connection>(
            test_bus::sharedConnection());
        server = new sdbusplus::asio::object_server(*conn, true);
        // NOLINTEND(cppcoreguidelines-owning-memory)

        test_bus::requestName(**conn, mapper::busName);
        auto mapperIface =
            server->add_interface(mapper::path, mapper::interface);
        mapperIface->register_method(
            mapper::subtree,
            [](const std::string&, int32_t, const std::vector<std::string>&)
                -> GetSubTreeType { return mapperReply; });
        mapperIface->initialize();
    }

    void SetUp() override
    {
        if (server == nullptr)
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        mapperReply.clear();
    }

    void TearDown() override
    {
        // Cancel the reaper and drain the io so that no pending handler
        // outlives sensorMap/reaperTimer (they are captured by reference).
        reaperTimer.cancel();
        test_bus::runFor(test_bus::sharedIo(), 30ms);
        sensorMap.clear();
        if (server != nullptr)
        {
            for (const auto& iface : configIfaces)
            {
                server->remove_interface(iface);
            }
        }
        configIfaces.clear();
        test_bus::runFor(test_bus::sharedIo(), 10ms);
    }

    static std::shared_ptr<sdbusplus::asio::connection>& bus()
    {
        return *conn;
    }

    static std::string owner()
    {
        return bus()->get_unique_name();
    }

    static bool runUntil(const std::function<bool()>& pred,
                         std::chrono::milliseconds timeout = 5s)
    {
        return test_bus::runUntil(test_bus::sharedIo(), pred, timeout);
    }

    std::shared_ptr<ExternalSensor> makeSensor(
        const std::string& name, const std::string& units, double timeoutSecs,
        std::vector<Threshold>&& thresholdsIn = {},
        uint16_t number = defaultSensorNumber, uint8_t lunIn = defaultLun)
    {
        return std::make_shared<ExternalSensor>(
            extType, *server, bus(), name, units, std::move(thresholdsIn),
            std::string(boardPrefix) + name, 100.0, 0.0, timeoutSecs,
            PowerState::always, number, lunIn);
    }

    // Hosts a fake Entity-Manager configuration interface on our connection.
    void addConfigIface(const std::string& path, const std::string& iface,
                        const ConfigProps& props)
    {
        auto dbusIface = server->add_interface(path, iface);
        for (const auto& prop : props)
        {
            const std::string& key = prop.first;
            std::visit(
                [&dbusIface, &key](const auto& val) {
                    dbusIface->register_property(key, val);
                },
                prop.second);
        }
        dbusIface->initialize();
        configIfaces.push_back(dbusIface);
    }

    // Adds a configuration object and announces it in the mapper reply.
    void addConfig(const std::string& leaf, const ConfigProps& base,
                   const ConfigProps& threshold = {})
    {
        const std::string path = std::string(boardPrefix) + leaf;
        std::vector<std::string> ifaces;
        if (!base.empty())
        {
            addConfigIface(path, extIface, base);
            ifaces.emplace_back(extIface);
        }
        if (!threshold.empty())
        {
            addConfigIface(path, extThresholdIface, threshold);
            ifaces.emplace_back(extThresholdIface);
        }
        std::vector<std::pair<std::string, std::vector<std::string>>> owners;
        owners.emplace_back(owner(), std::move(ifaces));
        mapperReply.emplace_back(path, std::move(owners));
    }

    template <typename T>
    static T getProperty(const std::string& path, const std::string& iface,
                         const std::string& prop)
    {
        struct State
        {
            T value{};
            bool done = false;
        };
        auto state = std::make_shared<State>();
        bus()->async_method_call(
            [state](const boost::system::error_code& ec,
                    const std::variant<T>& val) {
                if (!ec)
                {
                    state->value = std::get<T>(val);
                }
                state->done = true;
            },
            owner(), path, "org.freedesktop.DBus.Properties", "Get", iface,
            prop);
        EXPECT_TRUE(runUntil([state] { return state->done; }));
        return state->value;
    }

    static boost::system::error_code setValue(const std::string& path,
                                              double newValue)
    {
        struct State
        {
            boost::system::error_code ec;
            bool done = false;
        };
        auto state = std::make_shared<State>();
        bus()->async_method_call(
            [state](const boost::system::error_code& ec) {
                state->ec = ec;
                state->done = true;
            },
            owner(), path, "org.freedesktop.DBus.Properties", "Set", valueIface,
            "Value", std::variant<double>(newValue));
        EXPECT_TRUE(runUntil([state] { return state->done; }));
        return state->ec;
    }

    SensorMap sensorMap;
    boost::asio::steady_timer reaperTimer{test_bus::sharedIo()};
    std::vector<std::shared_ptr<sdbusplus::asio::dbus_interface>> configIfaces;

    static std::shared_ptr<sdbusplus::asio::connection>* conn;
    static sdbusplus::asio::object_server* server;
    static GetSubTreeType mapperReply;
};

std::shared_ptr<sdbusplus::asio::connection>* ExternalSensorTest::conn =
    nullptr;
sdbusplus::asio::object_server* ExternalSensorTest::server = nullptr;
GetSubTreeType ExternalSensorTest::mapperReply;

// ---------------------------------------------------------------------------
// ExternalSensor class
// ---------------------------------------------------------------------------

// The daemon's main(), run in a forked child (see ForkMain.hpp) so its
// start-up code and signal/timer handlers are exercised.
TEST_F(ExternalSensorTest, Main_RunsInChild_StartsAndStops)
{
    fork_main::run(test_bus::sharedIo(), externalSensorMain,
                   std::chrono::milliseconds(6500),
                   [] { fork_main::pokeConfig(sensorType); });
    SUCCEED();
}

TEST_F(ExternalSensorTest, Constructor_ValidUnits_PublishesValueInterface)
{
    auto sensor = makeSensor("Ext Temp-1", "DegreesC", 0.0, {}, 7, 2);
    const std::string path =
        "/xyz/openbmc_project/sensors/temperature/Ext_Temp_1";

    EXPECT_EQ(sensor->name, "Ext_Temp_1");
    EXPECT_EQ(sensor->sensorInterface->get_object_path(), path);
    EXPECT_EQ(sensor->configInterface, extIface);
    EXPECT_TRUE(sensor->isSensorSettable);
    EXPECT_EQ(sensor->sensorNumber, 7);
    EXPECT_EQ(sensor->lun, 2);
    ASSERT_NE(sensor->association, nullptr);
    EXPECT_EQ(sensor->getThresholdInterface(Level::WARNING), nullptr);

    EXPECT_EQ(getProperty<std::string>(path, valueIface, "Unit"),
              "xyz.openbmc_project.Sensor.Value.Unit.DegreesC");
    EXPECT_DOUBLE_EQ(getProperty<double>(path, valueIface, "MaxValue"), 100.0);
    EXPECT_DOUBLE_EQ(getProperty<double>(path, valueIface, "MinValue"), 0.0);
}

TEST_F(ExternalSensorTest, Constructor_UnitsNotInAllowList_ThrowsRuntimeError)
{
    EXPECT_THROW(makeSensor("Ext Bad Units", "Furlongs", 0.0),
                 std::runtime_error);
}

TEST_F(ExternalSensorTest, Constructor_FullUnitsName_ThrowsInvalidArgument)
{
    // getPathForUnits() accepts the full D-Bus unit name, but
    // convertToFullUnits() only accepts the short one.
    EXPECT_THROW(makeSensor("Ext Full Units",
                            "xyz.openbmc_project.Sensor.Value.Unit.Volts", 0.0),
                 std::invalid_argument);
}

TEST_F(ExternalSensorTest, Constructor_WithThresholds_CreatesThresholdIfaces)
{
    std::vector<Threshold> thr;
    thr.emplace_back(Level::WARNING, Direction::HIGH, 80.0);
    auto sensor = makeSensor("Ext Thr", "Volts", 0.0, std::move(thr));

    auto warn = sensor->getThresholdInterface(Level::WARNING);
    ASSERT_NE(warn, nullptr);
    EXPECT_EQ(warn->get_object_path(),
              "/xyz/openbmc_project/sensors/voltage/Ext_Thr");
    EXPECT_EQ(sensor->getThresholdInterface(Level::CRITICAL), nullptr);
    // The missing opposite (LOW) threshold is filled in by the base class.
    EXPECT_EQ(sensor->thresholds.size(), 2U);
}

TEST_F(ExternalSensorTest, IsAliveAndPerishable_ZeroTimeout_NeverPerishable)
{
    auto sensor = makeSensor("Ext NoTimeout", "Watts", 0.0);
    sensor->initWriteHook([](const std::chrono::steady_clock::time_point&) {});
    const auto now = std::chrono::steady_clock::now();

    sensor->writeBegin(now);

    EXPECT_FALSE(sensor->isAliveAndPerishable());
    EXPECT_FALSE(sensor->isAliveAndFresh(now));
}

TEST_F(ExternalSensorTest, IsAliveAndPerishable_PositiveTimeout_TrueAfterWrite)
{
    auto sensor = makeSensor("Ext Perish", "Watts", 2.0);
    const auto now = std::chrono::steady_clock::now();

    EXPECT_FALSE(sensor->isAliveAndPerishable());
    EXPECT_FALSE(sensor->isAliveAndFresh(now));

    sensor->writeBegin(now);
    EXPECT_TRUE(sensor->isAliveAndPerishable());
    EXPECT_TRUE(sensor->isAliveAndFresh(now));

    // Second write while already alive takes the quiet path.
    sensor->writeBegin(now + 1s);
    EXPECT_TRUE(sensor->isAliveAndPerishable());
    EXPECT_EQ(sensor->ageElapsed(now + 1s), 0s);
}

TEST_F(ExternalSensorTest, AgeAccounting_AfterWrite_ElapsedAndRemainingMatch)
{
    auto sensor = makeSensor("Ext Age", "Amperes", 1.5);
    const auto t0 = std::chrono::steady_clock::now();
    sensor->writeBegin(t0);

    EXPECT_EQ(sensor->ageElapsed(t0 + 500ms), 500ms);
    EXPECT_EQ(sensor->ageRemaining(t0 + 500ms), 1000ms);
    EXPECT_EQ(sensor->ageRemaining(t0 + 2s), -500ms);

    EXPECT_TRUE(sensor->isAliveAndFresh(t0 + 1s));
    // Freshness uses a strict "<" against the timeout.
    EXPECT_FALSE(sensor->isAliveAndFresh(t0 + 1500ms));
    EXPECT_FALSE(sensor->isAliveAndFresh(t0 + 2s));
}

TEST_F(ExternalSensorTest, SetSensorValue_External_InvokesWriteHookAndAlive)
{
    auto sensor = makeSensor("Ext Hook", "Percent", 1.0);
    int hookCalls = 0;
    std::chrono::steady_clock::time_point hookNow{};
    sensor->initWriteHook(
        [&hookCalls, &hookNow](const std::chrono::steady_clock::time_point& t) {
            ++hookCalls;
            hookNow = t;
        });
    ASSERT_TRUE(sensor->externalSetHook);

    const auto before = std::chrono::steady_clock::now();
    double old = 0.0;
    EXPECT_EQ(sensor->setSensorValue(42.0, old), 1);
    const auto after = std::chrono::steady_clock::now();

    EXPECT_EQ(hookCalls, 1);
    EXPECT_GE(hookNow, before);
    EXPECT_LE(hookNow, after);
    EXPECT_DOUBLE_EQ(sensor->value, 42.0);
    EXPECT_TRUE(sensor->overriddenState);
    EXPECT_TRUE(sensor->isAliveAndPerishable());
    EXPECT_TRUE(sensor->isAliveAndFresh(hookNow));
}

TEST_F(ExternalSensorTest, SetSensorValue_NaN_StillMarksAlive)
{
    // A non-finite external value skips markAvailable() but still counts as
    // a write for timeout purposes.
    auto sensor = makeSensor("Ext NaN Write", "Percent", 1.0);
    int hookCalls = 0;
    sensor->initWriteHook(
        [&hookCalls](const std::chrono::steady_clock::time_point&) {
            ++hookCalls;
        });

    double old = 0.0;
    sensor->setSensorValue(nan, old);

    EXPECT_EQ(hookCalls, 1);
    EXPECT_TRUE(std::isnan(sensor->value));
    EXPECT_TRUE(sensor->isAliveAndPerishable());
}

TEST_F(ExternalSensorTest, ExternalSetHook_SensorDestroyed_IgnoredSafely)
{
    auto sensor = makeSensor("Ext Gone", "Percent", 1.0);
    int hookCalls = 0;
    sensor->initWriteHook(
        [&hookCalls](const std::chrono::steady_clock::time_point&) {
            ++hookCalls;
        });
    auto hookCopy = sensor->externalSetHook;
    ASSERT_TRUE(hookCopy);

    sensor.reset();
    hookCopy(1.0);

    EXPECT_EQ(hookCalls, 0);
}

TEST_F(ExternalSensorTest, DbusSet_Value_OverridesAndInvokesHook)
{
    auto sensor = makeSensor("Ext Dbus Set", "CFM", 3.0);
    int hookCalls = 0;
    sensor->initWriteHook(
        [&hookCalls](const std::chrono::steady_clock::time_point&) {
            ++hookCalls;
        });
    const std::string path =
        "/xyz/openbmc_project/sensors/airflow/Ext_Dbus_Set";

    EXPECT_FALSE(setValue(path, 55.5));

    EXPECT_EQ(hookCalls, 1);
    EXPECT_DOUBLE_EQ(sensor->value, 55.5);
    EXPECT_TRUE(sensor->overriddenState);
    EXPECT_DOUBLE_EQ(getProperty<double>(path, valueIface, "Value"), 55.5);
}

TEST_F(ExternalSensorTest, WriteInvalidate_AfterOverride_ValueBecomesNaN)
{
    auto sensor = makeSensor("Ext Invalidate", "Pascals", 1.0);
    sensor->initWriteHook([](const std::chrono::steady_clock::time_point&) {});
    const std::string path =
        "/xyz/openbmc_project/sensors/pressure/Ext_Invalidate";
    ASSERT_FALSE(setValue(path, 12.0));
    ASSERT_TRUE(sensor->isAliveAndPerishable());

    sensor->writeInvalidate();

    EXPECT_FALSE(sensor->isAliveAndPerishable());
    EXPECT_FALSE(sensor->overriddenState);
    EXPECT_TRUE(std::isnan(sensor->value));
    EXPECT_TRUE(std::isnan(getProperty<double>(path, valueIface, "Value")));
}

TEST_F(ExternalSensorTest, CheckThresholds_AboveWarningHigh_AssertsAlarm)
{
    std::vector<Threshold> thr;
    thr.emplace_back(Level::WARNING, Direction::HIGH, 80.0);
    auto sensor = makeSensor("Ext Alarm", "DegreesC", 0.0, std::move(thr));
    sensor->initWriteHook([](const std::chrono::steady_clock::time_point&) {});
    const std::string path =
        "/xyz/openbmc_project/sensors/temperature/Ext_Alarm";
    const std::string warnIface = thresholds::getInterface(Level::WARNING);

    EXPECT_FALSE(getProperty<bool>(path, warnIface, "WarningAlarmHigh"));

    double old = 0.0;
    sensor->setSensorValue(90.0, old);

    EXPECT_TRUE(getProperty<bool>(path, warnIface, "WarningAlarmHigh"));
    EXPECT_FALSE(getProperty<bool>(path, warnIface, "WarningAlarmLow"));
}

// ---------------------------------------------------------------------------
// updateReaper()
// ---------------------------------------------------------------------------

TEST_F(ExternalSensorTest, UpdateReaper_NoPerishableSensors_TimerLeftIdle)
{
    const auto now = std::chrono::steady_clock::now();
    const auto sentinel = now + 1h;
    reaperTimer.expires_at(sentinel);

    sensorMap["null"] = nullptr;
    sensorMap["static"] = makeSensor("Ext Reap Static", "Volts", 0.0);
    sensorMap["static"]->writeBegin(now);
    // Perishable but never written: not alive.
    sensorMap["idle"] = makeSensor("Ext Reap Idle", "Volts", 1.0);

    updateReaper(sensorMap, reaperTimer, now);

    EXPECT_EQ(reaperTimer.expiry(), sentinel);
    EXPECT_FALSE(sensorMap["idle"]->isAliveAndPerishable());
}

TEST_F(ExternalSensorTest, UpdateReaper_FreshSensors_SchedulesEarliestExpiry)
{
    const auto now = std::chrono::steady_clock::now();
    sensorMap["a"] = makeSensor("Ext Reap A", "Volts", 5.0);
    sensorMap["b"] = makeSensor("Ext Reap B", "Volts", 2.0);
    sensorMap["c"] = makeSensor("Ext Reap C", "Volts", 4.0);
    for (const auto& entry : sensorMap)
    {
        entry.second->writeBegin(now);
    }

    updateReaper(sensorMap, reaperTimer, now);

    EXPECT_EQ(reaperTimer.expiry(), now + 2s);
    for (const auto& entry : sensorMap)
    {
        EXPECT_TRUE(entry.second->isAliveAndFresh(now));
    }
    // TearDown() cancels the pending wait, exercising the
    // operation_aborted branch of the timer handler.
}

TEST_F(ExternalSensorTest, UpdateReaper_StaleSensor_InvalidatedOthersKept)
{
    const auto now = std::chrono::steady_clock::now();
    sensorMap["stale"] = makeSensor("Ext Reap Stale", "Volts", 0.1);
    sensorMap["fresh"] = makeSensor("Ext Reap Fresh", "Volts", 3.0);
    sensorMap["stale"]->writeBegin(now - 1s);
    sensorMap["fresh"]->writeBegin(now);

    updateReaper(sensorMap, reaperTimer, now);

    EXPECT_FALSE(sensorMap["stale"]->isAliveAndPerishable());
    EXPECT_TRUE(std::isnan(sensorMap["stale"]->value));
    EXPECT_TRUE(sensorMap["fresh"]->isAliveAndPerishable());
    EXPECT_EQ(reaperTimer.expiry(), now + 3s);
}

TEST_F(ExternalSensorTest, UpdateReaper_TimerExpires_ReapsSensor)
{
    auto sensor = makeSensor("Ext Reap Timer", "Volts", 0.05);
    sensor->initWriteHook([](const std::chrono::steady_clock::time_point&) {});
    sensorMap["timer"] = sensor;
    double old = 0.0;
    sensor->setSensorValue(7.0, old);
    ASSERT_TRUE(sensor->isAliveAndPerishable());

    updateReaper(sensorMap, reaperTimer, std::chrono::steady_clock::now());

    // The 50 ms timeout elapses while the io runs; the timer handler calls
    // updateReaper() again, which invalidates the sensor.
    EXPECT_TRUE(
        runUntil([&sensor] { return !sensor->isAliveAndPerishable(); }, 2s));
    EXPECT_TRUE(std::isnan(sensor->value));
    EXPECT_FALSE(sensor->overriddenState);
}

TEST_F(ExternalSensorTest, UpdateReaper_Rescheduled_PreviousWaitAborted)
{
    const auto now = std::chrono::steady_clock::now();
    sensorMap["r"] = makeSensor("Ext Reap Resched", "Volts", 1.0);
    sensorMap["r"]->writeBegin(now);

    updateReaper(sensorMap, reaperTimer, now);
    // Rescheduling cancels the first wait (operation_aborted, ignored).
    updateReaper(sensorMap, reaperTimer, now + 200ms);
    test_bus::runFor(test_bus::sharedIo(), 20ms);

    EXPECT_EQ(reaperTimer.expiry(), now + 1s);
    EXPECT_TRUE(sensorMap["r"]->isAliveAndPerishable());
}

// ---------------------------------------------------------------------------
// createSensors()
// ---------------------------------------------------------------------------

ConfigProps validBase(const std::string& name, const std::string& units)
{
    return {{"Name", name},
            {"Units", units},
            {"MinValue", 0.0},
            {"MaxValue", 100.0}};
}

ConfigProps without(ConfigProps props, const std::string& key)
{
    std::erase_if(props, [&key](const auto& p) { return p.first == key; });
    return props;
}

ConfigProps with(ConfigProps props, const std::string& key,
                 const BasicVariantType& val)
{
    props = without(std::move(props), key);
    props.emplace_back(key, val);
    return props;
}

TEST_F(ExternalSensorTest, CreateSensors_FirstScan_CreatesOnlyValidConfigs)
{
    const ConfigProps base = validBase("Ext Cfg Valid A", "DegreesC");

    // Invalid configurations: each one is rejected by a different check.
    addConfig("NoBase", {}, {{"Name", std::string("NoBase")}});
    addConfig("NoMin", without(base, "MinValue"));
    addConfig("NanMin", with(base, "MinValue", nan));
    addConfig("NoMax", without(base, "MaxValue"));
    addConfig("InfMax",
              with(base, "MaxValue", std::numeric_limits<double>::infinity()));
    addConfig("NegTimeout", with(base, "Timeout", -1.0));
    addConfig("NanTimeout", with(base, "Timeout", nan));
    addConfig("NoName", without(base, "Name"));
    addConfig("EmptyName", with(base, "Name", std::string()));
    addConfig("NoUnits",
              without(with(base, "Name", std::string("NoUnits")), "Units"));
    addConfig("EmptyUnits", with(with(base, "Name", std::string("EmptyU")),
                                 "Units", std::string()));
    addConfig("BadUnits", validBase("Ext Cfg Bad Units", "Furlongs"));

    // Valid configurations.
    ConfigProps propsA = with(base, "Timeout", 2.5);
    propsA.emplace_back("SensorNumber", uint32_t{12});
    propsA.emplace_back("LUN", uint32_t{1});
    addConfig("Ext_Cfg_Valid_A", propsA,
              {{"Name", std::string("upper")},
               {"Severity", 0.0},
               {"Direction", std::string("greater than")},
               {"Value", 90.0}});

    ConfigProps propsB = validBase("Ext Cfg Valid B", "Volts");
    propsB.emplace_back("SensorNumber", uint32_t{70000});
    propsB.emplace_back("LUN", uint32_t{9});
    // Malformed threshold (no Severity/Direction): logged, sensor still made.
    addConfig("Ext_Cfg_Valid_B", propsB, {{"Name", std::string("broken")}});

    createSensors(*server, sensorMap, bus(), nullptr, reaperTimer);

    // All configurations are handled in a single callback, so once both
    // valid sensors exist every invalid one has been processed as well.
    ASSERT_TRUE(runUntil([this] {
        return sensorMap.contains("Ext Cfg Valid A") &&
               sensorMap.contains("Ext Cfg Valid B");
    }));

    ASSERT_EQ(sensorMap.size(), 3U);
    ASSERT_TRUE(sensorMap.contains("Ext Cfg Bad Units"));
    EXPECT_EQ(sensorMap["Ext Cfg Bad Units"], nullptr);

    auto sensorA = sensorMap["Ext Cfg Valid A"];
    ASSERT_NE(sensorA, nullptr);
    EXPECT_EQ(sensorA->configurationPath,
              std::string(boardPrefix) + "Ext_Cfg_Valid_A");
    EXPECT_EQ(sensorA->sensorNumber, 12);
    EXPECT_EQ(sensorA->lun, 1);
    EXPECT_DOUBLE_EQ(sensorA->maxValue, 100.0);
    EXPECT_NE(sensorA->getThresholdInterface(Level::WARNING), nullptr);

    auto sensorB = sensorMap["Ext Cfg Valid B"];
    ASSERT_NE(sensorB, nullptr);
    EXPECT_EQ(sensorB->sensorNumber, defaultSensorNumber);
    EXPECT_EQ(sensorB->lun, defaultLun);
    EXPECT_TRUE(sensorB->thresholds.empty());

    // The write hook installed by createSensors() reschedules the reaper
    // with the 2.5 s timeout of sensor A.
    const auto before = std::chrono::steady_clock::now();
    double old = 0.0;
    sensorA->setSensorValue(10.0, old);
    const auto after = std::chrono::steady_clock::now();
    EXPECT_TRUE(sensorA->isAliveAndPerishable());
    EXPECT_GE(reaperTimer.expiry(), before + 2500ms);
    EXPECT_LE(reaperTimer.expiry(), after + 2500ms);

    // Sensor B has no timeout: an external write does not make it
    // perishable.
    sensorB->setSensorValue(1.0, old);
    EXPECT_FALSE(sensorB->isAliveAndPerishable());
}

TEST_F(ExternalSensorTest, CreateSensors_Rescan_RecreatesOnlyChangedSensors)
{
    addConfig("Ext_Rescan_X", validBase("Ext Rescan X", "Watts"));
    addConfig("Ext_Rescan_Y", validBase("Ext Rescan Y", "Watts"));

    createSensors(*server, sensorMap, bus(), nullptr, reaperTimer);
    ASSERT_TRUE(runUntil([this] {
        return sensorMap.contains("Ext Rescan X") &&
               sensorMap.contains("Ext Rescan Y");
    }));
    std::weak_ptr<ExternalSensor> oldX = sensorMap["Ext Rescan X"];
    const ExternalSensor* oldY = sensorMap["Ext Rescan Y"].get();
    ASSERT_FALSE(oldX.expired());
    ASSERT_NE(oldY, nullptr);

    // A new configuration appears, and X is signalled as changed. The
    // unrelated entry sorts first so the matching loop also iterates past a
    // non-matching path.
    addConfig("Ext_Rescan_Z", validBase("Ext Rescan Z", "Watts"));
    const std::string unrelated = "/a/unrelated/path";
    boost::container::flat_set<std::string> changed{
        unrelated, std::string(boardPrefix) + "Ext_Rescan_X"};
    auto sensorsChanged =
        std::make_shared<boost::container::flat_set<std::string>>(
            std::move(changed));

    createSensors(*server, sensorMap, bus(), sensorsChanged, reaperTimer);
    ASSERT_TRUE(
        runUntil([this] { return sensorMap.contains("Ext Rescan Z"); }));

    EXPECT_TRUE(oldX.expired());
    ASSERT_NE(sensorMap["Ext Rescan X"], nullptr);
    EXPECT_EQ(sensorMap["Ext Rescan Y"].get(), oldY);
    ASSERT_NE(sensorMap["Ext Rescan Z"], nullptr);
    ASSERT_EQ(sensorsChanged->size(), 1U);
    EXPECT_EQ(*sensorsChanged->begin(), unrelated);
}

} // namespace
