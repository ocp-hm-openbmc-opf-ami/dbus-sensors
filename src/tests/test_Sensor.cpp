#include "StubSensor.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"
#include "sensor.hpp"

#include <boost/asio/io_context.hpp>
#include <boost/system/error_code.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

namespace
{

using thresholds::Direction;
using thresholds::Level;
using thresholds::Threshold;

constexpr double nan = std::numeric_limits<double>::quiet_NaN();

class SensorTest : public testing::Test
{
  protected:
    std::shared_ptr<sdbusplus::asio::connection> noConn;
};

TEST_F(SensorTest, Constructor_EscapesNameAndComputesHysteresis)
{
    StubSensor sensor({}, noConn, PowerState::always, false, false, 200.0,
                      100.0, "CPU 1-Temp");

    EXPECT_EQ(sensor.name, "CPU_1_Temp");
    EXPECT_EQ(sensor.configInterface,
              "xyz.openbmc_project.Configuration.TestType");
    EXPECT_DOUBLE_EQ(sensor.hysteresisTrigger, 1.0);
    EXPECT_DOUBLE_EQ(sensor.hysteresisPublish, 0.01);
    EXPECT_TRUE(std::isnan(sensor.value));
    EXPECT_FALSE(sensor.inError());
}

TEST_F(SensorTest, Constructor_MaxBelowMin_NegativeHysteresis)
{
    // Pre-scan finding #37: no validation of max/min ordering.
    StubSensor sensor({}, noConn, PowerState::always, false, false, 0.0, 100.0);
    EXPECT_LT(sensor.hysteresisTrigger, 0.0);
}

TEST_F(SensorTest, GetThresholdInterface_OutOfRangeLevel_ReturnsNull)
{
    StubSensor sensor({}, noConn);
    EXPECT_EQ(sensor.getThresholdInterface(Level::ERROR), nullptr);
    EXPECT_EQ(sensor.getThresholdInterface(Level::WARNING), nullptr);
}

TEST_F(SensorTest, PropertyNames_AllLevels_Built)
{
    EXPECT_EQ(Sensor::propertyLevel(Level::WARNING, Direction::HIGH),
              "WarningHigh");
    EXPECT_EQ(Sensor::propertyLevel(Level::CRITICAL, Direction::LOW),
              "CriticalLow");
    EXPECT_EQ(Sensor::propertyLevel(Level::HARDSHUTDOWN, Direction::ERROR), "");
    EXPECT_EQ(Sensor::propertyLevel(Level::ERROR, Direction::HIGH), "");

    EXPECT_EQ(Sensor::propertyAlarm(Level::SOFTSHUTDOWN, Direction::HIGH),
              "SoftShutdownAlarmHigh");
    EXPECT_EQ(Sensor::propertyAlarm(Level::PERFORMANCELOSS, Direction::LOW),
              "PerformanceLossAlarmLow");
    EXPECT_EQ(Sensor::propertyAlarm(Level::WARNING, Direction::ERROR), "");
    EXPECT_EQ(Sensor::propertyAlarm(Level::ERROR, Direction::LOW), "");
}

TEST_F(SensorTest, RequiresUpdate_NaNAndValues_Compared)
{
    StubSensor sensor({}, noConn);
    EXPECT_FALSE(sensor.requiresUpdate(nan, nan));
    EXPECT_TRUE(sensor.requiresUpdate(nan, 1.0));
    EXPECT_TRUE(sensor.requiresUpdate(1.0, nan));
    EXPECT_FALSE(sensor.requiresUpdate(1.0, 1.0));
    // FEATURE_APISENSOR_SUPPORT: any change is published (finding #38).
    EXPECT_TRUE(sensor.requiresUpdate(1.0, 1.0 + 1e-12));
}

TEST_F(SensorTest, SetSensorError_Accessors_ReturnNotAllowed)
{
    SetSensorError err;
    EXPECT_STREQ(err.name(), "xyz.openbmc_project.Common.Errors.NotAllowed");
    EXPECT_STREQ(err.description(), "Not allowed to set property value.");
    EXPECT_EQ(err.get_errno(), EACCES);
}

TEST_F(SensorTest, SetSensorValue_NotSettable_ThrowsSetSensorError)
{
    StubSensor sensor({}, noConn);
    double old = 0.0;
    EXPECT_THROW(sensor.setSensorValue(5.0, old), SetSensorError);
    EXPECT_FALSE(sensor.overriddenState);
}

TEST_F(SensorTest, SetSensorValue_Settable_OverridesAndChecksThresholds)
{
    StubSensor sensor({}, noConn, PowerState::always, true);
    double hookValue = 0.0;
    sensor.externalSetHook = [&hookValue](double v) { hookValue = v; };
    double old = 0.0;

    EXPECT_EQ(sensor.setSensorValue(42.0, old), 1);

    EXPECT_DOUBLE_EQ(old, 42.0);
    EXPECT_DOUBLE_EQ(hookValue, 42.0);
    EXPECT_DOUBLE_EQ(sensor.value, 42.0);
    EXPECT_TRUE(sensor.overriddenState);
    EXPECT_EQ(sensor.checkCount, 1);
}

TEST_F(SensorTest, SetSensorValue_InternalSet_RespectsOverride)
{
    StubSensor sensor({}, noConn);
    sensor.internalSet = true;
    double old = 0.0;

    sensor.setSensorValue(3.0, old);
    EXPECT_DOUBLE_EQ(old, 3.0);

    sensor.overriddenState = true;
    sensor.setSensorValue(9.0, old);
    EXPECT_DOUBLE_EQ(old, 3.0);
}

TEST_F(SensorTest, UpdateValue_ValidReading_UpdatesState)
{
    StubSensor sensor({Threshold(Level::CRITICAL, Direction::HIGH, 90.0, 1.0)},
                      noConn);

    sensor.updateValue(95.0);

    EXPECT_DOUBLE_EQ(sensor.value, 95.0);
    EXPECT_TRUE(sensor.hadValidValue);
    EXPECT_EQ(sensor.checkCount, 1);
    EXPECT_FALSE(sensor.lastCheckResult);
}

TEST_F(SensorTest, UpdateValue_NaNReading_NotMarkedValid)
{
    StubSensor sensor({}, noConn);
    sensor.updateValue(nan);
    EXPECT_FALSE(sensor.hadValidValue);
    EXPECT_EQ(sensor.checkCount, 1);
}

TEST_F(SensorTest, UpdateValue_Overridden_Ignored)
{
    StubSensor sensor({}, noConn);
    sensor.overriddenState = true;
    sensor.updateValue(10.0);
    EXPECT_TRUE(std::isnan(sensor.value));
    EXPECT_EQ(sensor.checkCount, 0);
}

TEST_F(SensorTest, IncrementError_ReachesThreshold_MarksNonFunctional)
{
    StubSensor sensor({}, noConn);
    sensor.updateValue(10.0);

    for (size_t i = 0; i < errorThreshold - 1; ++i)
    {
        sensor.incrementError();
        EXPECT_FALSE(sensor.inError());
    }
    sensor.incrementError();
    EXPECT_TRUE(sensor.inError());
    EXPECT_TRUE(std::isnan(sensor.value));

    // Further errors are ignored once in error.
    sensor.incrementError();
    EXPECT_EQ(sensor.errCount, errorThreshold);

    sensor.markFunctional(true);
    EXPECT_EQ(sensor.errCount, 0U);
}

TEST_F(SensorTest, MarkAvailable_NoInterface_NoOp)
{
    StubSensor sensor({}, noConn);
    sensor.errCount = 3;
    sensor.markAvailable(false);
    EXPECT_EQ(sensor.errCount, 3U);
}

TEST_F(SensorTest, UpdateProperty_NullInterface_UpdatesOldValue)
{
    StubSensor sensor({}, noConn);
    std::shared_ptr<sdbusplus::asio::dbus_interface> none;
    double old = 1.0;

    sensor.updateProperty(none, old, 2.0, "Value");
    EXPECT_DOUBLE_EQ(old, 2.0);

    sensor.updateProperty(none, old, 2.0, "Value");
    EXPECT_DOUBLE_EQ(old, 2.0);
}

// ---------------------------------------------------------------------------
// D-Bus backed tests (private session bus provided by the test container)
// ---------------------------------------------------------------------------

class SensorBusTest : public testing::Test
{
  protected:
    void SetUp() override
    {
        conn = test_bus::sharedConnection();
        if (!conn)
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        objServer = std::make_unique<sdbusplus::asio::object_server>(conn);
    }

    void TearDown() override
    {
        test_bus::runFor(io, std::chrono::milliseconds(50));
    }

    void attachInterfaces(StubSensor& sensor, const std::string& objPath)
    {
        sensor.sensorInterface =
            objServer->add_interface(objPath, sensorValueInterface);
        sensor.association =
            objServer->add_interface(objPath, association::interface);
        sensor.thresholdInterfaces[0] = objServer->add_interface(
            objPath, thresholds::getInterface(Level::WARNING));
        sensor.thresholdInterfaces[1] = objServer->add_interface(
            objPath, thresholds::getInterface(Level::CRITICAL));
    }

    // Issues an asynchronous Properties.Set on this connection's own object.
    template <typename T>
    void setProperty(const std::string& objPath, const std::string& iface,
                     const std::string& prop, T value, int& done, bool& failed)
    {
        conn->async_method_call(
            [&done, &failed](const boost::system::error_code& ec) {
                failed = static_cast<bool>(ec);
                ++done;
            },
            conn->get_unique_name(), objPath, "org.freedesktop.DBus.Properties",
            "Set", iface, prop, std::variant<T>(value));
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    std::unique_ptr<sdbusplus::asio::object_server> objServer;
};

TEST_F(SensorBusTest, SetInitialProperties_RegistersAndServesProperties)
{
    const std::string objPath = "/xyz/openbmc_project/sensors/temperature/S1";
    StubSensor sensor({Threshold(Level::WARNING, Direction::HIGH, 80.0),
                       Threshold(Level::CRITICAL, Direction::LOW, 5.0, 0.5),
                       Threshold(Level::PERFORMANCELOSS, Direction::HIGH, 70.0),
                       Threshold(Level::WARNING, Direction::ERROR, 1.0)},
                      conn, PowerState::always, false, true);
    attachInterfaces(sensor, objPath);

    sensor.setInitialProperties(sensor_paths::unitDegreesC);

    // Hysteresis defaults to hysteresisTrigger when not configured.
    EXPECT_DOUBLE_EQ(sensor.thresholds[0].hysteresis, sensor.hysteresisTrigger);
    EXPECT_DOUBLE_EQ(sensor.thresholds[1].hysteresis, 0.5);
    // Missing opposite thresholds are filled in.
    EXPECT_GT(sensor.thresholds.size(), 4U);
    EXPECT_NE(sensor.valueMutabilityInterface, nullptr);
    EXPECT_NE(sensor.availableInterface, nullptr);
    EXPECT_NE(sensor.operationalInterface, nullptr);

    // External set of a non-settable sensor is rejected over D-Bus.
    int done = 0;
    bool failed = false;
    setProperty(objPath, sensorValueInterface, "Value", 12.0, done, failed);
    ASSERT_TRUE(test_bus::runUntil(io, [&done] { return done == 1; }));
    EXPECT_TRUE(failed);

    // Threshold writes are persisted (EntityManager absent) and invalidate
    // the cached value.
    sensor.value = 50.0;
    setProperty(objPath, thresholds::getInterface(Level::WARNING),
                "WarningHigh", 85.0, done, failed);
    ASSERT_TRUE(test_bus::runUntil(io, [&done] { return done == 2; }));
    EXPECT_FALSE(failed);
    EXPECT_DOUBLE_EQ(sensor.thresholds[0].value, 85.0);
    EXPECT_TRUE(std::isnan(sensor.value));

    // Availability: unchanged write is a no-op, false clears the value.
    setProperty(objPath, availableInterfaceName, "Available", true, done,
                failed);
    ASSERT_TRUE(test_bus::runUntil(io, [&done] { return done == 3; }));
    sensor.updateValue(30.0);
    setProperty(objPath, availableInterfaceName, "Available", false, done,
                failed);
    ASSERT_TRUE(test_bus::runUntil(io, [&done] { return done == 4; }));
    EXPECT_TRUE(std::isnan(sensor.value));

    test_bus::runFor(io, std::chrono::milliseconds(100));
}

TEST_F(SensorBusTest, SetInitialProperties_WithLabel_PersistsByLabel)
{
    const std::string objPath = "/xyz/openbmc_project/sensors/temperature/S2";
    StubSensor sensor({Threshold(Level::WARNING, Direction::HIGH, 80.0)}, conn,
                      PowerState::always, true);
    attachInterfaces(sensor, objPath);
    sensor.availableInterface =
        objServer->add_interface(objPath, availableInterfaceName);
    sensor.operationalInterface =
        objServer->add_interface(objPath, operationalInterfaceName);
    sensor.operationalInterface->register_property("Functional", true);
    sensor.operationalInterface->initialize();
    sensor.availableInterface->register_property("Available", true);
    sensor.availableInterface->initialize();

    sensor.setInitialProperties(sensor_paths::unitVolts, "temp1", 2, 1);

    int done = 0;
    bool failed = false;
    setProperty(objPath, thresholds::getInterface(Level::WARNING), "WarningLow",
                1.0, done, failed);
    ASSERT_TRUE(test_bus::runUntil(io, [&done] { return done == 1; }));
    EXPECT_FALSE(failed);

    // Settable sensor accepts an external value.
    setProperty(objPath, sensorValueInterface, "Value", 3.3, done, failed);
    ASSERT_TRUE(test_bus::runUntil(io, [&done] { return done == 2; }));
    EXPECT_FALSE(failed);
    EXPECT_DOUBLE_EQ(sensor.value, 3.3);
    EXPECT_TRUE(sensor.overriddenState);
}

TEST_F(SensorBusTest, StatusInterfaces_ErrorsAndRecovery_PropertiesUpdated)
{
    const std::string objPath = "/xyz/openbmc_project/sensors/voltage/S3";
    StubSensor sensor({}, conn);
    attachInterfaces(sensor, objPath);
    sensor.setInitialProperties(sensor_paths::unitVolts);

    sensor.updateValue(1.2);
    for (size_t i = 0; i < errorThreshold; ++i)
    {
        sensor.incrementError();
    }
    EXPECT_TRUE(sensor.inError());
    sensor.markAvailable(false);
    EXPECT_EQ(sensor.errCount, 0U);
    sensor.updateValue(1.3);
    EXPECT_DOUBLE_EQ(sensor.value, 1.3);

    // Setting a property that was never registered only logs an error.
    double old = 0.0;
    sensor.updateProperty(sensor.association, old, 5.0, "NotRegistered");
    EXPECT_DOUBLE_EQ(old, 5.0);

    test_bus::runFor(io, std::chrono::milliseconds(100));
}

// Must run last in this binary: setInitialProperties() creates the
// file-static power matches and function-static timers in Utils.cpp. They
// outlive every test; the shared io_context and connection they bind to are
// intentionally kept alive until process exit (see TestBus.hpp).
TEST(SensorPowerGateTest, PowerGatedSensor_HostOff_ReadingsSuppressed)
{
    auto& io = test_bus::sharedIo();
    auto conn = test_bus::sharedConnection();
    if (!conn)
    {
        GTEST_SKIP() << "D-Bus session bus not available";
    }
    const std::string objPath = "/xyz/openbmc_project/sensors/voltage/S4";
    StubSensor sensor({Threshold(Level::WARNING, Direction::LOW, 1.0, 0.1)},
                      conn, PowerState::on);
    sdbusplus::asio::object_server server(conn, true);
    sensor.sensorInterface =
        server.add_interface(objPath, sensorValueInterface);
    sensor.thresholdInterfaces[0] =
        server.add_interface(objPath, thresholds::getInterface(Level::WARNING));
    sensor.setInitialProperties(sensor_paths::unitVolts);

    EXPECT_FALSE(sensor.readingStateGood());

    sensor.updateValue(0.5);
    EXPECT_TRUE(std::isnan(sensor.value));
    EXPECT_EQ(sensor.checkCount, 0);

    sensor.errCount = 2;
    sensor.incrementError();
    EXPECT_EQ(sensor.errCount, 0U); // markAvailable(false) resets the count

    // The host, post and chassis state services are absent: each initial
    // Properties.Get is retried twice on a 15 s timer before giving up.
    test_bus::runFor(io, std::chrono::milliseconds(31500));
    EXPECT_FALSE(sensor.readingStateGood());
}

} // namespace
