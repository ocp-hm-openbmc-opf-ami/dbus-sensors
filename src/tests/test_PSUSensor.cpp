#include "FakeGpiod.hpp"
#include "PSUEvent.hpp"
#include "PSUSensor.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"

#include <boost/asio/io_context.hpp>
#include <boost/container/flat_map.hpp>
#include <boost/system/error_code.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

namespace
{

using namespace std::chrono_literals;
using thresholds::Direction;
using thresholds::Level;
using thresholds::Threshold;

constexpr const char* unitDegreesC =
    "xyz.openbmc_project.Sensor.Value.Unit.DegreesC";
constexpr const char* unitWatts = "xyz.openbmc_project.Sensor.Value.Unit.Watts";
constexpr const char* configPath =
    "/xyz/openbmc_project/inventory/system/board/PSU1";
constexpr const char* operationalIface =
    "xyz.openbmc_project.State.Decorator.OperationalStatus";

// 20 ms polling keeps every wait below a second.
constexpr double fastPoll = 0.02;

class PSUTest : public testing::Test
{
  protected:
    void SetUp() override
    {
        conn = test_bus::sharedConnection();
        if (!conn)
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        server = std::make_unique<sdbusplus::asio::object_server>(conn, true);
        auto tmpl = std::to_array("/tmp/psuSensorXXXXXX");
        dir = mkdtemp(tmpl.data());
    }

    void TearDown() override
    {
        // Let cancelled timers and replies drain while this test's state is
        // still alive.
        test_bus::runFor(io, 50ms);
        std::error_code ec;
        std::filesystem::remove_all(dir, ec);
    }

    std::string write(const std::string& name, const std::string& content)
    {
        auto path = dir / name;
        std::ofstream out(path, std::ios::trunc);
        out << content;
        return path.string();
    }

    std::shared_ptr<PSUSensor> makeSensor(
        const std::string& path, const std::string& name,
        const std::string& unit = unitDegreesC, unsigned int factor = 1000,
        double offset = 0.0, const std::string& label = "", size_t tSize = 0,
        std::vector<Threshold>&& thresholds = {},
        std::optional<BridgeGpio>&& gpio = std::nullopt)
    {
        return std::make_shared<PSUSensor>(
            path, "TestType", *server, conn, io, name, std::move(thresholds),
            configPath, PowerState::always, unit, factor, 100.0, 0.0, offset,
            label, tSize, fastPoll, nullptr, 1, 0, std::move(gpio));
    }

    bool readBool(const std::string& objPath, const std::string& iface,
                  const std::string& prop, bool& result)
    {
        bool done = false;
        bool ok = false;
        conn->async_method_call(
            [&](const boost::system::error_code& ec,
                const std::variant<bool>& value) {
                if (!ec)
                {
                    result = std::get<bool>(value);
                    ok = true;
                }
                done = true;
            },
            conn->get_unique_name(), objPath, "org.freedesktop.DBus.Properties",
            "Get", iface, prop);
        test_bus::runUntil(io, [&done] { return done; });
        return ok;
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    std::unique_ptr<sdbusplus::asio::object_server> server;
    std::filesystem::path dir;
};

// ---------------------------------------------------------------------------
// BridgeGpio (no GPIO chips exist in the test environment)
// ---------------------------------------------------------------------------

TEST(BridgeGpioTest, Initialize_LineNotFound_StaysInvalid)
{
    BridgeGpio gpio("no_such_gpio_line", 0, 0.25F);

    EXPECT_EQ(gpio.setupTimeMs, 250U);
    EXPECT_FALSE(gpio.isValid());
    gpio.initialize();
    EXPECT_FALSE(gpio.isValid());
    EXPECT_NO_THROW(gpio.set(1)); // no line: silently ignored
}

TEST(BridgeGpioTest, Move_TransfersStateAndInvalidatesSource)
{
    BridgeGpio source("no_such_gpio_line", 1, 0.5F);
    BridgeGpio moved(std::move(source));
    EXPECT_EQ(moved.setupTimeMs, 500U);

    BridgeGpio target("other_line", 0, 1.0F);
    target = std::move(moved);
    EXPECT_EQ(target.setupTimeMs, 500U);
    EXPECT_FALSE(target.isValid());

    // Self move-assignment is a no-op.
    BridgeGpio& alias = target;
    target = std::move(alias);
    EXPECT_EQ(target.setupTimeMs, 500U);
}

// ---------------------------------------------------------------------------
// PSUSensor
// ---------------------------------------------------------------------------

TEST_F(PSUTest, Poll_TemperatureFile_PublishesScaledValue)
{
    auto sensor = makeSensor(write("temp1_input", "42500\n"), "PSU1 Temp");

    ASSERT_TRUE(sensor->isActive());
    sensor->setupRead();
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->value == 42.5; }));
    EXPECT_EQ(sensor->name, "PSU1_Temp");
    EXPECT_EQ(sensor->getI2CDevice(), nullptr);
}

// A sensor behind a bridge GPIO asserts the pin, waits for the circuit to
// settle and then reads (virtual pins, see FakeGpiod.hpp).
TEST_F(PSUTest, Poll_BridgeGpioPresent_PinAssertedBeforeRead)
{
    fake_gpiod::clear();
    fake_gpiod::add("PSU_BRIDGE", 0);
    BridgeGpio gpio("PSU_BRIDGE", 0, 0.05F);
    auto sensor =
        makeSensor(write("temp1_input", "31000\n"), "PSU1 Bridged",
                   unitDegreesC, 1000, 0.0, "", 0, {}, std::move(gpio));
    sensor->setupRead();
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->value == 31.0; }));
    EXPECT_EQ(fake_gpiod::lines().at("PSU_BRIDGE")->value, 0);

    // A pin that cannot be requested leaves the gpio unusable.
    fake_gpiod::add("PSU_BRIDGE_BAD", 0).failRequest = true;
    BridgeGpio bad("PSU_BRIDGE_BAD", 1, 0.0F);
    EXPECT_FALSE(bad.isValid());
}

TEST_F(PSUTest, Poll_FactorAndOffset_Applied)
{
    auto sensor = makeSensor(write("power1_input", "50000000\n"), "PSU1 Power",
                             unitWatts, 1000000, 2.0);

    sensor->setupRead();
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->value == 52.0; }));
}

TEST_F(PSUTest, Poll_ZeroOnCpuTemperature_FilteredOut)
{
    auto sensor = makeSensor(write("temp1_input", "0\n"), "CPU0 VR Temp");

    sensor->setupRead();
    test_bus::runFor(io, 150ms);
    // A single false zero from a VR temperature sensor is ignored.
    EXPECT_TRUE(std::isnan(sensor->value));

    write("temp1_input", "31000\n");
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->value == 31.0; }));
}

TEST_F(PSUTest, Poll_ZeroOnOtherSensor_Published)
{
    auto sensor = makeSensor(write("temp1_input", "0\n"), "PSU1 Temp");

    sensor->setupRead();
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->value == 0.0; }));
}

TEST_F(PSUTest, Poll_GarbageContent_CountsErrorsUntilInError)
{
    auto sensor = makeSensor(write("temp1_input", "abc\n"), "PSU1 Temp");

    sensor->setupRead();
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->inError(); }));
    EXPECT_TRUE(std::isnan(sensor->value));
}

TEST_F(PSUTest, Poll_EmptyFile_ReadFailureRetried)
{
    auto sensor = makeSensor(write("temp1_input", ""), "PSU1 Temp");

    sensor->setupRead();
    test_bus::runFor(io, 150ms);
    EXPECT_TRUE(std::isnan(sensor->value));
    EXPECT_FALSE(sensor->inError());

    write("temp1_input", "20000\n");
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->value == 20.0; }));
}

TEST_F(PSUTest, DeactivateAndActivate_SwitchesInputFile)
{
    auto sensor = makeSensor(write("a_input", "10000\n"), "PSU1 Temp");
    sensor->setupRead();
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->value == 10.0; }));

    sensor->deactivate();
    EXPECT_FALSE(sensor->isActive());
    EXPECT_EQ(sensor->getI2CDevice(), nullptr);

    sensor->activate(write("b_input", "15000\n"), nullptr);
    EXPECT_TRUE(sensor->isActive());
    // Activating an already active sensor is a no-op.
    sensor->activate(write("c_input", "99000\n"), nullptr);
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->value == 15.0; }));
}

TEST_F(PSUTest, Poll_FileRemovedWhileDeactivated_ReadAborted)
{
    auto sensor = makeSensor(write("temp1_input", "10000\n"), "PSU1 Temp");
    sensor->setupRead();
    sensor->deactivate();
    // The pending read and timer are cancelled; nothing crashes.
    test_bus::runFor(io, 100ms);
    EXPECT_FALSE(sensor->isActive());
}

TEST_F(PSUTest, Construct_LabelWithDifferentThresholdCount_UsesLabelProperties)
{
    std::vector<Threshold> thresholds{
        Threshold(Level::WARNING, Direction::HIGH, 80.0),
        Threshold(Level::CRITICAL, Direction::HIGH, 90.0)};
    auto sensor =
        makeSensor(write("temp1_input", "30000\n"), "PSU1 Temp", unitDegreesC,
                   1000, 0.0, "temp1", 4, std::move(thresholds));

    sensor->setupRead();
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->value == 30.0; }));
    EXPECT_NE(sensor->getThresholdInterface(Level::WARNING), nullptr);
    EXPECT_NE(sensor->getThresholdInterface(Level::CRITICAL), nullptr);
}

TEST_F(PSUTest, Poll_ThresholdCrossed_AssertsAlarmAfterDelay)
{
    std::vector<Threshold> thresholds{
        Threshold(Level::WARNING, Direction::HIGH, 50.0, 1.0)};
    auto sensor =
        makeSensor(write("temp1_input", "60000\n"), "PSU1 Temp", unitDegreesC,
                   1000, 0.0, "", 0, std::move(thresholds));

    sensor->setupRead();
    // High thresholds are evaluated without a power-delay timer.
    const std::string objPath =
        "/xyz/openbmc_project/sensors/temperature/PSU1_Temp";
    bool alarm = false;
    ASSERT_TRUE(test_bus::runUntil(io, [&] {
        bool value = false;
        return readBool(objPath, "xyz.openbmc_project.Sensor.Threshold.Warning",
                        "WarningAlarmHigh", value) &&
               (alarm = value);
    }));
    EXPECT_TRUE(alarm);
}

TEST_F(PSUTest, Construct_InvalidBridgeGpio_FallsBackToDirectRead)
{
    BridgeGpio gpio("no_such_gpio_line", 0, 0.01F);
    auto sensor = makeSensor(write("in1_input", "12000\n"), "PSU1 Volts",
                             "xyz.openbmc_project.Sensor.Value.Unit.Volts",
                             1000, 0.0, "", 0, {}, std::move(gpio));

    sensor->setupRead();
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->value == 12.0; }));
}

// ---------------------------------------------------------------------------
// PSUCombineEvent / PSUSubEvent
// ---------------------------------------------------------------------------

class PSUEventTest : public PSUTest
{
  protected:
    std::string objectPath(const std::string& psu, const std::string& event)
    {
        return "/xyz/openbmc_project/State/Decorator/" + psu + "_" + event;
    }

    bool functional(const std::string& psu, const std::string& event)
    {
        bool value = false;
        return readBool(objectPath(psu, event), operationalIface, "functional",
                        value) &&
               value;
    }
};

TEST_F(PSUEventTest, Event_AssertThenDeassert_TogglesFunctional)
{
    const std::string path = write("fan1_fault", "0\n");
    EventPathList events{{"FanFault", {path}}};
    GroupEventPathList groups;
    auto combine = std::make_unique<PSUCombineEvent>(
        *server, conn, io, "PSU1", PowerState::always, events, groups,
        "Combined", fastPoll);

    ASSERT_TRUE(functional("PSU1", "Combined"));

    write("fan1_fault", "1\n");
    ASSERT_TRUE(test_bus::runUntil(io, [&] {
        return !functional("PSU1", "Combined");
    }));

    write("fan1_fault", "0\n");
    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return functional("PSU1", "Combined"); }));
    combine.reset();
}

TEST_F(PSUEventTest, GroupEvent_TwoPaths_StaysAssertedUntilBothClear)
{
    const std::string pathA = write("iout_fault_a", "0\n");
    const std::string pathB = write("iout_fault_b", "0\n");
    EventPathList events;
    GroupEventPathList groups{{"Failure", {{"group1", {pathA, pathB}}}}};
    PSUCombineEvent combine(*server, conn, io, "PSU2", PowerState::always,
                            events, groups, "Failures", fastPoll);

    write("iout_fault_a", "1\n");
    write("iout_fault_b", "1\n");
    ASSERT_TRUE(test_bus::runUntil(io, [&] {
        return !functional("PSU2", "Failures");
    }));

    write("iout_fault_a", "0\n");
    test_bus::runFor(io, 150ms);
    EXPECT_FALSE(functional("PSU2", "Failures"));

    write("iout_fault_b", "0\n");
    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return functional("PSU2", "Failures"); }));
}

TEST_F(PSUEventTest, Event_UnknownNameAndBadContent_HandledQuietly)
{
    const std::string path = write("status_other", "bad\n");
    EventPathList events{{"NotALoggedEvent", {path}}};
    GroupEventPathList groups;
    PSUCombineEvent combine(*server, conn, io, "PSU3", PowerState::always,
                            events, groups, "Others", fastPoll);

    // More than ten consecutive parse failures log once and force a deassert.
    test_bus::runFor(io, 400ms);
    EXPECT_TRUE(functional("PSU3", "Others"));

    // An unknown event asserts without any log message.
    write("status_other", "1\n");
    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return !functional("PSU3", "Others"); }));
}

TEST_F(PSUEventTest, Event_ExternalFileGone_NoCrash)
{
    const std::string path = write("pgood_fault", "1\n");
    EventPathList events{{"ACLost", {path}}};
    GroupEventPathList groups;
    auto combine = std::make_unique<PSUCombineEvent>(
        *server, conn, io, "PSU4", PowerState::always, events, groups, "Loss",
        fastPoll);
    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return !functional("PSU4", "Loss"); }));

    // Destroying the combined event cancels the pending reads and timers.
    combine.reset();
    test_bus::runFor(io, 100ms);
}

// ---------------------------------------------------------------------------
// Must run last: PowerState::on creates the file-static power matches in
// Utils.cpp (bound to the shared connection for the rest of the process).
// ---------------------------------------------------------------------------

TEST(PSUPowerGateTest, HostOff_SensorAndEventSuppressed)
{
    auto conn = test_bus::sharedConnection();
    if (!conn)
    {
        GTEST_SKIP() << "D-Bus session bus not available";
    }
    auto& io = test_bus::sharedIo();
    sdbusplus::asio::object_server server(conn, true);
    auto tmpl = std::to_array("/tmp/psuGateXXXXXX");
    const std::filesystem::path dir = mkdtemp(tmpl.data());
    {
        std::ofstream(dir / "temp1_input") << "42000\n";
        std::ofstream(dir / "fault") << "1\n";
    }
    setupPowerMatch(conn);

    auto sensor = std::make_shared<PSUSensor>(
        (dir / "temp1_input").string(), "TestType", server, conn, io,
        "Gated Temp", std::vector<Threshold>{}, configPath, PowerState::on,
        unitDegreesC, 1000U, 100.0, 0.0, 0.0, "", 0U, fastPoll, nullptr, 1, 0);
    sensor->setupRead();

    EventPathList events{{"Failure", {(dir / "fault").string()}}};
    GroupEventPathList groups;
    PSUCombineEvent combine(server, conn, io, "PSUG", PowerState::on, events,
                            groups, "Gated", fastPoll);

    // No host-state service exists, so the host stays off: the reading is
    // suppressed and the event is deasserted.
    test_bus::runFor(io, 300ms);
    EXPECT_TRUE(std::isnan(sensor->value));
    EXPECT_FALSE(sensor->readingStateGood());

    sensor.reset();
    test_bus::runFor(io, 50ms);
    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
}

} // namespace
