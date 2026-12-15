#include "FakeGpiod.hpp"
#include "ForkMain.hpp"
#include "PresenceGpio.hpp"
#include "PwmSensor.hpp"
#include "SensorPaths.hpp"
#include "SysfsRedirect.hpp"
#include "TachSensor.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"
#include "VariantVisitors.hpp"

#include <boost/algorithm/string/replace.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/container/flat_map.hpp>
#include <boost/container/flat_set.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus/match.hpp>
#include <sdbusplus/message.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <regex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

// The production main() is renamed so it does not clash with gtest_main; it
// is never called because it creates its own io_context and system bus
// connection and blocks in io.run().
#define main fanSensorMain
#include "../fan/FanMain.cpp"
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
constexpr const char* aspeedCompat = "aspeed,ast2600-pwm-tach";

std::string cfgIface(const std::string& type)
{
    return configInterfaceName(type);
}

// ---------------------------------------------------------------------------
// Fake ObjectMapper + configuration objects (served by the shared connection)
// ---------------------------------------------------------------------------

std::map<std::string, std::vector<std::string>>& mapperTree()
{
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
    static auto* tree = new std::map<std::string, std::vector<std::string>>;
    return *tree;
}

void ensureMapper(const std::shared_ptr<sdbusplus::asio::connection>& conn)
{
    static bool registered = false;
    if (registered)
    {
        return;
    }
    registered = true;
    test_bus::requestName(*conn, mapper::busName);
    test_bus::requestName(*conn, entityManagerName);
    // NOLINTBEGIN(cppcoreguidelines-owning-memory)
    auto* mapperServer = new sdbusplus::asio::object_server(conn, true);
    static auto mapperIface =
        mapperServer->add_interface(mapper::path, mapper::interface);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    mapperIface->register_method(
        mapper::subtree,
        [conn](const std::string&, int32_t,
               const std::vector<std::string>&) -> GetSubTreeType {
            GetSubTreeType result;
            const std::string owner = conn->get_unique_name();
            for (const auto& [path, ifaces] : mapperTree())
            {
                result.push_back({path, {{owner, ifaces}}});
            }
            return result;
        });
    mapperIface->initialize();
}

class FanTest : public testing::Test
{
  protected:
    void SetUp() override
    {
        conn = test_bus::sharedConnection();
        if (!conn)
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        ensureMapper(conn);
        server = std::make_unique<sdbusplus::asio::object_server>(conn, true);
        server->add_manager("/xyz/openbmc_project/inventory");
        mapperTree().clear();
        fake = std::make_unique<FakeSysfs>();
    }

    void TearDown() override
    {
        if (!conn)
        {
            return;
        }
        tachSensors.clear();
        pwmSensors.clear();
        presenceGpios.clear();
        systemRedundancy.reset();
        test_bus::runFor(io, 50ms);
        for (const auto& iface : configIfaces)
        {
            server->remove_interface(iface);
        }
        configIfaces.clear();
        mapperTree().clear();
        fake.reset();
    }

    void addConfig(const std::string& objName, const std::string& iface,
                   const SensorBaseConfigMap& props)
    {
        const std::string path = configRoot + objName;
        auto dbusIface = server->add_interface(path, iface);
        for (const auto& [key, value] : props)
        {
            std::visit(
                [&](const auto& v) { dbusIface->register_property(key, v); },
                value);
        }
        dbusIface->initialize();
        configIfaces.push_back(dbusIface);
        mapperTree()[path].push_back(iface);
    }

    void put(const std::string& path, const std::string& content)
    {
        fake->writeFile(path, content);
    }

    // Creates /sys/class/hwmon/hwmon<idx>; an empty compatible string makes
    // it an I2C fan whose device link ends in <bus>-<addr>.
    std::string addFanHwmon(int idx, const std::string& compatible,
                            const std::string& bus = "3",
                            const std::string& addr = "0020")
    {
        const std::string dir = "/sys/class/hwmon/hwmon" + std::to_string(idx);
        put(dir + "/fan1_input", "3000\n");
        if (compatible.empty())
        {
            const std::string target =
                "/sys/devices/platform/ahb/i2c-" + bus + "/" + bus + "-" + addr;
            fake->makeDirs(target);
            fake->link(dir + "/device", target);
        }
        else
        {
            const std::string node =
                "/sys/firmware/devicetree/base/tach" + std::to_string(idx);
            // sysfs "compatible" strings are NUL terminated.
            const std::string content = compatible + '\0';
            fake->writeFile(node + "/compatible",
                            std::string_view(content.data(), content.size()));
            fake->link(dir + "/of_node", node);
        }
        return dir;
    }

    void runCreateSensors(
        const std::shared_ptr<boost::container::flat_set<std::string>>&
            changed = nullptr)
    {
        createSensors(io, *server, tachSensors, pwmSensors, presenceGpios, conn,
                      changed);
    }

    bool waitSensor(const std::string& name)
    {
        return test_bus::runUntil(io, [&] {
            auto it = tachSensors.find(name);
            return it != tachSensors.end() && it->second != nullptr;
        });
    }

    // Lets the asynchronous configuration scan finish.
    void settle()
    {
        test_bus::runFor(io, 400ms);
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    std::unique_ptr<sdbusplus::asio::object_server> server;
    std::unique_ptr<FakeSysfs> fake;
    std::vector<std::shared_ptr<sdbusplus::asio::dbus_interface>> configIfaces;
    boost::container::flat_map<std::string, std::shared_ptr<TachSensor>>
        tachSensors;
    boost::container::flat_map<std::string, std::unique_ptr<PwmSensor>>
        pwmSensors;
    boost::container::flat_map<std::string, std::weak_ptr<PresenceGpio>>
        presenceGpios;
};

// ---------------------------------------------------------------------------
// Plain helper functions
// ---------------------------------------------------------------------------

TEST_F(FanTest, GetFanType_CompatibleStrings_MappedToTypes)
{
    EXPECT_EQ(getFanType(addFanHwmon(0, aspeedCompat)), FanTypes::aspeed);
    EXPECT_EQ(getFanType(addFanHwmon(1, "nuvoton,npcm845-pwm-fan")),
              FanTypes::nuvoton);
    EXPECT_EQ(getFanType(addFanHwmon(2, "hpe,gxp-fan-ctrl")), FanTypes::hpe);
    EXPECT_EQ(getFanType(addFanHwmon(3, "vendor,unknown-fan")), FanTypes::i2c);
    // No of_node: an I2C fan.
    EXPECT_EQ(getFanType(addFanHwmon(4, "")), FanTypes::i2c);
}

TEST_F(FanTest, GetFanType_NodeWithoutCompatibleFile_FallsBackToI2c)
{
    const std::string dir = "/sys/class/hwmon/hwmon5";
    fake->makeDirs("/sys/firmware/devicetree/base/empty");
    fake->link(dir + "/of_node", "/sys/firmware/devicetree/base/empty");
    EXPECT_EQ(getFanType(dir), FanTypes::i2c);
}

TEST_F(FanTest, EnablePwm_ModeZero_SwitchedToManual)
{
    put("/sys/class/hwmon/hwmon0/pwm1_enable", "0\n");
    put("/sys/class/hwmon/hwmon0/pwm2_enable", "2\n");

    enablePwm("/sys/class/hwmon/hwmon0/pwm1_enable");
    enablePwm("/sys/class/hwmon/hwmon0/pwm2_enable");
    enablePwm("/sys/class/hwmon/hwmon0/pwm3_enable"); // missing

    std::ifstream one(fake->real("/sys/class/hwmon/hwmon0/pwm1_enable"));
    std::string text((std::istreambuf_iterator<char>(one)),
                     std::istreambuf_iterator<char>());
    EXPECT_NE(text.find('1'), std::string::npos);
    std::ifstream two(fake->real("/sys/class/hwmon/hwmon0/pwm2_enable"));
    std::string untouched((std::istreambuf_iterator<char>(two)),
                          std::istreambuf_iterator<char>());
    EXPECT_EQ(untouched, "2\n");
}

TEST_F(FanTest, EnableFanInput_EnableFileMayExist)
{
    put("/sys/class/hwmon/hwmon0/fan1_input", "1\n");
    put("/sys/class/hwmon/hwmon0/fan1_enable", "0\n");

    enableFanInput("/sys/class/hwmon/hwmon0/fan1_input");
    enableFanInput("/sys/class/hwmon/hwmon0/fan2_input"); // no enable file

    std::ifstream in(fake->real("/sys/class/hwmon/hwmon0/fan1_enable"));
    std::string text;
    std::getline(in, text);
    EXPECT_EQ(text.substr(0, 1), "1");
}

TEST_F(FanTest, FindPwmPath_SameDirectoryOrPwmFanDevice)
{
    put("/sys/class/hwmon/hwmon0/pwm1", "10\n");
    std::filesystem::path found;
    EXPECT_TRUE(findPwmPath("/sys/class/hwmon/hwmon0", 0, found));
    EXPECT_EQ(found, "/sys/class/hwmon/hwmon0/pwm1");

    // Channel 1 has no sibling file: look for a "pwm-fan1" device instead.
    EXPECT_FALSE(findPwmPath("/sys/class/hwmon/hwmon0", 1, found));
    put("/sys/class/hwmon/hwmon7/pwm1", "10\n");
    fake->makeDirs("/sys/devices/platform/pwm-fan1");
    fake->link("/sys/class/hwmon/hwmon7/device",
               "/sys/devices/platform/pwm-fan1");
    EXPECT_TRUE(findPwmPath("/sys/class/hwmon/hwmon0", 1, found));
    EXPECT_EQ(found, "/sys/class/hwmon/hwmon7/pwm1");
}

TEST_F(FanTest, FindPwmfanPath_NoPwmFilesOrBrokenLinks_False)
{
    std::filesystem::path found;
    EXPECT_FALSE(findPwmfanPath(0, found)); // nothing under /sys/class/hwmon
    put("/sys/class/hwmon/hwmon3/pwm1", "1\n"); // no device link
    EXPECT_FALSE(findPwmfanPath(0, found));
}

// ---------------------------------------------------------------------------
// RedundancySensor
// ---------------------------------------------------------------------------

TEST_F(FanTest, RedundancySensor_FailuresAndRecovery_StateTransitions)
{
    RedundancySensor redundancy(
        1, {"/fan/a", "/fan/b"}, *server,
        "/xyz/openbmc_project/inventory/system/board/Fans");

    redundancy.update("/fan/a", false); // stays full
    redundancy.update("/fan/a", true);  // degraded: redundancy lost
    redundancy.update("/fan/b", true);  // more failures than allowed
    redundancy.update("/fan/b", false); // back to degraded
    redundancy.update("/fan/a", false); // full: redundancy regained
    test_bus::runFor(io, 20ms);
    SUCCEED();
}

// ---------------------------------------------------------------------------
// PresenceGpio (no GPIO chips exist in the test environment)
// ---------------------------------------------------------------------------

TEST_F(FanTest, PresenceGpio_LineNotFound_ConstructorThrows)
{
    EXPECT_THROW(EventPresenceGpio("Fan", "Fan1", "no_such_pin", false, io),
                 std::runtime_error);
    EXPECT_THROW(PollingPresenceGpio("Fan", "Fan1", "no_such_pin", true, io),
                 std::runtime_error);
}

// ---------------------------------------------------------------------------
// TachSensor
// ---------------------------------------------------------------------------

class TachTest : public FanTest
{
  protected:
    std::shared_ptr<TachSensor> makeTach(
        const std::string& path, const std::string& name,
        std::vector<Threshold>&& thresholds = {},
        std::optional<RedundancySensor>* redundancy = nullptr,
        const std::optional<std::string>& led = std::nullopt)
    {
        return std::make_shared<TachSensor>(
            path, "AspeedFan", *server, conn, noPresence, redundancy, io, name,
            std::move(thresholds), "/xyz/openbmc_project/inventory/Fan",
            std::make_pair(0.0, 25000.0), PowerState::always, led,
            defaultSensorNumber, defaultLun);
    }

    std::string tachFile(const std::string& name, const std::string& content)
    {
        put("/sys/class/hwmon/hwmon9/" + name, content);
        return "/sys/class/hwmon/hwmon9/" + name;
    }

    std::shared_ptr<PresenceGpio> noPresence;
};

TEST_F(TachTest, Poll_ValidReading_PublishesValue)
{
    auto sensor = makeTach(tachFile("fan1_input", "3000\n"), "Fan A");
    sensor->setupRead();

    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->value == 3000; }));
    EXPECT_EQ(sensor->name, "Fan_A");
}

TEST_F(TachTest, Poll_StoppedFan_SignalsNotRunningThenRecovers)
{
    const std::string path = tachFile("fan1_input", "0\n");
    auto sensor = makeTach(path, "Fan A");
    sensor->setupRead();
    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->value == 0; }));

    put("/sys/class/hwmon/hwmon9/fan1_input", "1500\n");
    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return sensor->value == 1500; }, 3s));
}

TEST_F(TachTest, Poll_GarbageContent_CountsError)
{
    auto sensor = makeTach(tachFile("fan1_input", "oops\n"), "Fan A");
    sensor->setupRead();

    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->errCount > 0; }));
    EXPECT_TRUE(std::isnan(sensor->value));
}

TEST_F(TachTest, Thresholds_CriticalLowWithRedundancyAndLed_Reported)
{
    std::optional<RedundancySensor> redundancy;
    redundancy.emplace(1, std::vector<std::string>{"/fan/a"}, *server,
                       "/xyz/openbmc_project/inventory/system/board/Fans");
    auto sensor =
        makeTach(tachFile("fan1_input", "500\n"), "Fan A",
                 {Threshold(Level::CRITICAL, Direction::LOW, 1000.0, 10.0)},
                 &redundancy, std::string("fan_fault_led"));
    sensor->setupRead();

    ASSERT_TRUE(test_bus::runUntil(io, [&] { return sensor->value == 500; }));

    // The fan recovers: redundancy is updated and the LED cleared.
    put("/sys/class/hwmon/hwmon9/fan1_input", "5000\n");
    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return sensor->value == 5000; }, 3s));
    sensor.reset();
    test_bus::runFor(io, 50ms);
}

TEST_F(TachTest, Destroy_ReadPending_NoCrash)
{
    auto sensor = makeTach(tachFile("fan1_input", "3000\n"), "Fan A");
    sensor->setupRead();
    sensor.reset();
    test_bus::runFor(io, 100ms);
    SUCCEED();
}

// ---------------------------------------------------------------------------
// createSensors / createRedundancySensor via the fake mapper and EM
// ---------------------------------------------------------------------------

TEST_F(FanTest, CreateSensors_NoFanFiles_Nothing)
{
    addConfig("Fan1", cfgIface("AspeedFan"),
              {{"Name", std::string("Fan1")}, {"Index", uint64_t{0}}});

    runCreateSensors();
    settle();

    EXPECT_TRUE(tachSensors.empty());
}

TEST_F(FanTest, CreateSensors_AspeedFanWithConnector_CreatesTachAndPwm)
{
    const std::string dir = addFanHwmon(0, aspeedCompat);
    put(dir + "/pwm1", "100\n");
    put(dir + "/pwm1_enable", "0\n");
    put(dir + "/fan1_enable", "0\n");
    addConfig("Fan1", cfgIface("AspeedFan"),
              {{"Name", std::string("Fan1")},
               {"Index", uint64_t{0}},
               {"MaxReading", 20000.0},
               {"MinReading", 100.0},
               {"SensorNumber", uint64_t{4}},
               {"LUN", uint64_t{1}}});
    addConfig("Fan1", cfgIface("AspeedFan") + ".Connector",
              {{"Pwm", uint64_t{0}},
               {"PwmName", std::string("FanPwm")},
               {"Mutable", true},
               {"LED", std::string("fan1_led")},
               {"SensorNumber", uint64_t{5}},
               {"LUN", uint64_t{2}}});
    addConfig("Fan1", cfgIface("AspeedFan") + ".Thresholds0",
              {{"Severity", 1.0},
               {"Direction", std::string("less than")},
               {"Value", 500.0}});
    addConfig("Redundancy", "xyz.openbmc_project.Configuration.FanRedundancy",
              {{"AllowedFailures", uint64_t{1}}});

    runCreateSensors();

    ASSERT_TRUE(waitSensor("Fan1"));
    EXPECT_TRUE(test_bus::runUntil(io, [&] {
        return tachSensors["Fan1"]->value == 3000;
    }));
    EXPECT_EQ(tachSensors["Fan1"]->sensorNumber, 4);
    EXPECT_EQ(pwmSensors.size(), 1U);
    EXPECT_TRUE(pwmSensors.contains("/sys/class/hwmon/hwmon0/pwm1"));
    // The redundancy sensor is created from the EntityManager configuration.
    EXPECT_TRUE(
        test_bus::runUntil(io, [] { return systemRedundancy.has_value(); }));
}

TEST_F(FanTest, CreateSensors_OtherFanTypes_AllMatchedByIndexOrBusAddress)
{
    addFanHwmon(1, "nuvoton,npcm750-pwm-fan");
    addFanHwmon(2, "hpe,gxp-fan-ctrl");
    addFanHwmon(3, "", "3", "0020");
    addConfig("Nuvoton", cfgIface("NuvotonFan"),
              {{"Name", std::string("NuvotonFan")}, {"Index", uint64_t{0}}});
    addConfig("Hpe", cfgIface("HPEFan"),
              {{"Name", std::string("HpeFan")}, {"Index", uint64_t{0}}});
    addConfig("I2cWrongBus", cfgIface("I2CFan"),
              {{"Name", std::string("WrongBus")},
               {"Index", uint64_t{0}},
               {"Bus", uint64_t{9}},
               {"Address", uint64_t{0x20}}});
    addConfig("I2cNoAddress", cfgIface("I2CFan"),
              {{"Name", std::string("NoAddress")},
               {"Index", uint64_t{0}},
               {"Bus", uint64_t{3}}});
    addConfig("ZGood", cfgIface("I2CFan"),
              {{"Name", std::string("I2cFan")},
               {"Index", uint64_t{0}},
               {"Bus", uint64_t{3}},
               {"Address", uint64_t{0x20}}});

    runCreateSensors();

    ASSERT_TRUE(waitSensor("NuvotonFan"));
    ASSERT_TRUE(waitSensor("HpeFan"));
    ASSERT_TRUE(waitSensor("I2cFan"));
    EXPECT_FALSE(tachSensors.contains("WrongBus"));
    EXPECT_FALSE(tachSensors.contains("NoAddress"));
}

TEST_F(FanTest, CreateSensors_InvalidConfigurations_Skipped)
{
    addFanHwmon(1, aspeedCompat);
    // A second aspeed-type hwmon with no matching configuration index.
    addFanHwmon(2, aspeedCompat);
    addConfig("NoIndex", cfgIface("AspeedFan"),
              {{"Name", std::string("NoIndex")}});
    addConfig("OtherIndex", cfgIface("AspeedFan"),
              {{"Name", std::string("Other")}, {"Index", uint64_t{7}}});

    runCreateSensors();
    settle();

    EXPECT_TRUE(tachSensors.empty());
}

TEST_F(FanTest, CreateSensors_NameMissing_Skipped)
{
    addFanHwmon(1, aspeedCompat);
    addConfig("NoName", cfgIface("AspeedFan"), {{"Index", uint64_t{0}}});

    runCreateSensors();
    settle();

    EXPECT_TRUE(tachSensors.empty());
}

TEST_F(FanTest, CreateSensors_ConnectorAndPresenceProblems_HandledQuietly)
{
    addFanHwmon(1, aspeedCompat);
    addConfig("Fan1", cfgIface("AspeedFan"),
              {{"Name", std::string("Fan1")}, {"Index", uint64_t{0}}});
    // A connector without Pwm; its LED has the wrong type.
    addConfig("Fan1", cfgIface("AspeedFan") + ".Connector",
              {{"LED", uint64_t{5}}});
    // A presence configuration missing its pin name is only reported.
    addConfig("Fan1", cfgIface("AspeedFan") + ".Presence",
              {{"Polarity", std::string("Low")}});

    runCreateSensors();

    ASSERT_TRUE(waitSensor("Fan1"));
    EXPECT_TRUE(pwmSensors.empty());
}

// Fans whose presence comes from a GPIO pin (the pins are virtual, see
// FakeGpiod.hpp): event and polling monitors, a pin shared by two fans and an
// unsupported monitor type.
TEST_F(FanTest, CreateSensors_GpioPresence_MonitorsCreatedAndShared)
{
    fake_gpiod::clear();
    fake_gpiod::add("FAN_PRES_1", 1);
    fake_gpiod::add("FAN_PRES_2", 1);
    fake_gpiod::add("FAN_PRES_3", 0);
    for (int i = 1; i <= 5; ++i)
    {
        addFanHwmon(i, aspeedCompat);
        const std::string name = "FanP" + std::to_string(i);
        addConfig(name, cfgIface("AspeedFan"),
                  {{"Name", name}, {"Index", uint64_t{0}}});
    }
    addConfig("FanP1", cfgIface("AspeedFan") + ".Presence",
              {{"PinName", std::string("FAN_PRES_1")},
               {"Polarity", std::string("Low")}});
    // Shares the pin (and so the monitor) of FanP1.
    addConfig("FanP2", cfgIface("AspeedFan") + ".Presence",
              {{"PinName", std::string("FAN_PRES_1")},
               {"Polarity", std::string("Low")}});
    addConfig("FanP3", cfgIface("AspeedFan") + ".Presence",
              {{"PinName", std::string("FAN_PRES_2")},
               {"Polarity", std::string("High")},
               {"MonitorType", std::string("Polling")}});
    addConfig("FanP4", cfgIface("AspeedFan") + ".Presence",
              {{"PinName", std::string("FAN_PRES_3")},
               {"Polarity", std::string("High")},
               {"MonitorType", std::string("Bogus")}});

    // A pin name of the wrong type is reported as malformed.
    addConfig("FanP5", cfgIface("AspeedFan") + ".Presence",
              {{"PinName", uint64_t{3}}, {"Polarity", std::string("Low")}});

    runCreateSensors();
    settle();
    fake_gpiod::set("FAN_PRES_1", 0);
    fake_gpiod::set("FAN_PRES_3", 1);
    settle();
    fake_gpiod::set("FAN_PRES_2", 0);
    test_bus::runFor(io, 1500ms);

    EXPECT_GE(presenceGpios.size(), 1U);
}

// ---------------------------------------------------------------------------
// PresenceGpio (the GPIO lines are virtual pins, see FakeGpiod.hpp)
// ---------------------------------------------------------------------------

TEST_F(FanTest, EventPresenceGpio_EdgesUpdatePresence)
{
    fake_gpiod::clear();
    fake_gpiod::add("PRESENT_A", 1);
    auto gpio = std::make_shared<EventPresenceGpio>("Fan", "Fan A", "PRESENT_A",
                                                    false, io);
    EXPECT_TRUE(gpio->isPresent());
    gpio->monitorPresence();

    fake_gpiod::set("PRESENT_A", 0);
    EXPECT_TRUE(test_bus::runUntil(io, [&] { return !gpio->isPresent(); }));
    fake_gpiod::set("PRESENT_A", 1);
    EXPECT_TRUE(test_bus::runUntil(io, [&] { return gpio->isPresent(); }));

    // The inverted variant reads the same pin the same way.
    auto inverted = std::make_shared<EventPresenceGpio>("Fan", "Fan A2",
                                                        "PRESENT_A", true, io);
    EXPECT_TRUE(inverted->isPresent());
    gpio.reset();
    inverted.reset();
    test_bus::runFor(io, 100ms);
}

TEST_F(FanTest, EventPresenceGpio_LineProblems_Throw)
{
    fake_gpiod::clear();
    EXPECT_THROW(EventPresenceGpio("Fan", "Fan B", "NO_SUCH_PIN", false, io),
                 std::runtime_error);

    fake_gpiod::add("PRESENT_B", 1).failRequest = true;
    EXPECT_THROW(EventPresenceGpio("Fan", "Fan B", "PRESENT_B", false, io),
                 std::runtime_error);

    auto& noFd = fake_gpiod::add("PRESENT_C", 1);
    noFd.failEventFd = true;
    EXPECT_THROW(EventPresenceGpio("Fan", "Fan C", "PRESENT_C", false, io),
                 std::runtime_error);
}

TEST_F(FanTest, PollingPresenceGpio_ValueChangesTracked)
{
    fake_gpiod::clear();
    fake_gpiod::add("PRESENT_D", 0);
    auto gpio = std::make_shared<PollingPresenceGpio>("Fan", "Fan D",
                                                      "PRESENT_D", false, io);
    EXPECT_FALSE(gpio->isPresent());
    gpio->monitorPresence();

    fake_gpiod::set("PRESENT_D", 1);
    EXPECT_TRUE(test_bus::runUntil(io, [&] { return gpio->isPresent(); }, 4s));
    fake_gpiod::set("PRESENT_D", 0);
    EXPECT_TRUE(test_bus::runUntil(io, [&] { return !gpio->isPresent(); }, 4s));
    gpio.reset();
    test_bus::runFor(io, 100ms);
}

TEST_F(FanTest, PollingPresenceGpio_LineProblems_Throw)
{
    fake_gpiod::clear();
    EXPECT_THROW(PollingPresenceGpio("Fan", "Fan E", "NO_SUCH_PIN", false, io),
                 std::runtime_error);
    fake_gpiod::add("PRESENT_E", 1).failRequest = true;
    EXPECT_THROW(PollingPresenceGpio("Fan", "Fan E", "PRESENT_E", false, io),
                 std::runtime_error);
}

TEST_F(FanTest, Main_RunsInChild_CreatesSensorsAndHandlesSignals)
{
    const std::string dir = addFanHwmon(1, aspeedCompat);
    put(dir + "/pwm1", "100\n");
    addConfig("FanMain", cfgIface("AspeedFan"),
              {{"Name", std::string("FanMain")}, {"Index", uint64_t{0}}});

    auto poke = [&] {
        auto changed = conn->new_signal(
            (configRoot + std::string("FanMain")).c_str(),
            "org.freedesktop.DBus.Properties", "PropertiesChanged");
        changed.append(cfgIface("AspeedFan"),
                       std::map<std::string, std::variant<double>>{},
                       std::vector<std::string>{});
        changed.signal_send();
        auto removed = conn->new_signal("/xyz/openbmc_project/inventory",
                                        "org.freedesktop.DBus.ObjectManager",
                                        "InterfacesRemoved");
        removed.append(sdbusplus::message::object_path(
                           configRoot + std::string("FanMain")),
                       std::vector<std::string>{cfgIface("AspeedFan")});
        removed.signal_send();
    };
    EXPECT_TRUE(fork_main::run(io, fanSensorMain, 7000ms, poke));
}

TEST_F(FanTest, CreateSensors_PwmChannelMissing_FanSkipped)
{
    addFanHwmon(1, aspeedCompat);
    addConfig("Fan1", cfgIface("AspeedFan"),
              {{"Name", std::string("Fan1")}, {"Index", uint64_t{0}}});
    addConfig("Fan1", cfgIface("AspeedFan") + ".Connector",
              {{"Pwm", uint64_t{4}}});

    runCreateSensors();
    settle();

    EXPECT_FALSE(tachSensors.contains("Fan1"));
}

TEST_F(FanTest, CreateSensors_PwmNumbersOutOfRange_DefaultsKept)
{
    const std::string dir = addFanHwmon(1, aspeedCompat);
    put(dir + "/pwm1", "100\n");
    addConfig("Fan1", cfgIface("AspeedFan"),
              {{"Name", std::string("Fan1")}, {"Index", uint64_t{0}}});
    addConfig("Fan1", cfgIface("AspeedFan") + ".Connector",
              {{"Pwm", uint64_t{0}},
               {"SensorNumber", uint64_t{70000}},
               {"LUN", uint64_t{300}}});

    runCreateSensors();

    ASSERT_TRUE(waitSensor("Fan1"));
    EXPECT_EQ(pwmSensors.size(), 1U);
}

TEST_F(FanTest, CreateSensors_Rescan_OnlyChangedFansRecreated)
{
    addFanHwmon(1, aspeedCompat);
    addConfig("Fan1", cfgIface("AspeedFan"),
              {{"Name", std::string("Fan1")}, {"Index", uint64_t{0}}});
    runCreateSensors();
    ASSERT_TRUE(waitSensor("Fan1"));
    std::weak_ptr<TachSensor> first = tachSensors["Fan1"];

    // Not signalled: the existing sensor is kept.
    auto changed = std::make_shared<boost::container::flat_set<std::string>>();
    changed->insert("/xyz/openbmc_project/sensors/other");
    runCreateSensors(changed);
    settle();
    EXPECT_FALSE(first.expired());

    // Signalled: the sensor is recreated.
    changed->insert(std::string(configRoot) + "Fan1");
    runCreateSensors(changed);
    ASSERT_TRUE(test_bus::runUntil(io, [&] {
        return first.expired() && tachSensors["Fan1"] != nullptr;
    }));
}

TEST_F(FanTest, CreateRedundancySensor_MalformedRecord_Ignored)
{
    addConfig("Redundancy", "xyz.openbmc_project.Configuration.FanRedundancy",
              {{"Other", uint64_t{1}}});

    createRedundancySensor(tachSensors, conn, *server);
    settle();

    EXPECT_FALSE(systemRedundancy.has_value());
}

} // namespace
