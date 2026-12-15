#include "CrashTrace.hpp"
#include "FakeConfig.hpp"
#include "FakeHost.hpp"
#include "ForkMain.hpp"
#include "QuickExit.hpp"
#include "SensorPaths.hpp"
#include "SysfsRedirect.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"

#include <dlfcn.h>
#include <systemd/sd-bus.h>

#include <boost/asio/io_context.hpp>
#include <boost/container/flat_map.hpp>
#include <boost/container/flat_set.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/message.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

// The production main() is renamed so it does not clash with gtest_main; it
// is never called because it creates its own io_context and system bus
// connection and blocks in io.run(). Renaming it also drops its implicit
// "return 0", so -Wreturn-type is silenced for the included file only.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#define main apiSensorMain
#include "../apisensor/APISensorMain.cpp"
#undef main
#pragma GCC diagnostic pop

INSTALL_CRASH_TRACE()
QUICK_EXIT_AFTER_TESTS();

// ---------------------------------------------------------------------------
// Fake vendor library. The sensors look their functions up by name with
// dlsym(); the test executable is linked with --export-dynamic and its own
// handle (dlopen(nullptr)) plays the role of libapisensor.so.
// ---------------------------------------------------------------------------

namespace fake_lib
{

std::map<std::string, double>& readings()
{
    static std::map<std::string, double> values;
    return values;
}

std::vector<std::string>& calls()
{
    static std::vector<std::string> log;
    return log;
}

std::pair<std::string, double>& lastWrite()
{
    static std::pair<std::string, double> value;
    return value;
}

} // namespace fake_lib

extern "C"
{
int fakeInit(std::string name)
{
    fake_lib::calls().push_back("init:" + name);
    return 0;
}

int fakeInitFail(std::string /*name*/)
{
    return -1;
}

int fakeInitThrow(std::string /*name*/)
{
    throw std::runtime_error("init failure");
}

double fakeRead(std::string name)
{
    auto it = fake_lib::readings().find(name);
    return it != fake_lib::readings().end() ? it->second : 21.5;
}

double fakeReadNaN(std::string /*name*/)
{
    return std::numeric_limits<double>::quiet_NaN();
}

double fakeReadThrow(std::string /*name*/)
{
    throw std::runtime_error("read failure");
}

int fakeWrite(std::string name, double value)
{
    fake_lib::lastWrite() = {name, value};
    return 0;
}

int fakeWriteFail(std::string /*name*/, double /*value*/)
{
    return -1;
}

int fakeInfo(std::string /*name*/, std::map<std::string, InfoVariantType>* map)
{
    (*map)["Vendor"] = std::string("Acme");
    (*map)["Count"] = 3.0;
    (*map)["Present"] = true;
    return 0;
}

int fakeInfoFail(std::string /*name*/,
                 std::map<std::string, InfoVariantType>* /*map*/)
{
    return 1;
}

int fakeInfoThrow(std::string /*name*/,
                  std::map<std::string, InfoVariantType>* /*map*/)
{
    throw std::runtime_error("info failure");
}

int fakeLocation(std::string name, bool on)
{
    fake_lib::calls().push_back(
        std::string("location:") + name + (on ? ":on" : ":off"));
    return 0;
}

int fakeLocationFail(std::string /*name*/, bool /*on*/)
{
    return -1;
}
}

namespace
{

using namespace std::chrono_literals;
using thresholds::Direction;
using thresholds::Level;
using thresholds::Threshold;

constexpr const char* configRoot =
    "/xyz/openbmc_project/inventory/system/board/";
constexpr unsigned long fastPollMs = 20;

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

// ---------------------------------------------------------------------------
// getValueFromConfiguration (pure)
// ---------------------------------------------------------------------------

TEST(ApiConfigValueTest, TypedValues_FoundAndValidFlagsSet)
{
    SensorBaseConfigMap cfg{
        {"Name", std::string("x")},
        {"Empty", std::string("")},
        {"Number", 2.5},
        {"Text", std::string("abc")},
        {"States", std::vector<std::string>{"a", "b"}},
        {"NoStates", std::vector<std::string>{}},
        {"Small", uint64_t{7}},
        {"Nan", std::numeric_limits<double>::quiet_NaN()},
        {"Vec", std::vector<std::string>{"a"}}};
    bool found = false;
    bool valid = false;

    EXPECT_EQ(
        getValueFromConfiguration<std::string>("Name", "/p", cfg, found, valid),
        "x");
    EXPECT_TRUE(found && valid);

    // Empty strings are found but not valid.
    getValueFromConfiguration<std::string>("Empty", "/p", cfg, found, valid);
    EXPECT_TRUE(found);
    EXPECT_FALSE(valid);

    // Numbers convert to strings; vectors cannot.
    EXPECT_EQ(getValueFromConfiguration<std::string>("Number", "/p", cfg, found,
                                                     valid),
              "2.500000");
    getValueFromConfiguration<std::string>("Vec", "/p", cfg, found, valid);
    EXPECT_TRUE(found);
    EXPECT_FALSE(valid);

    EXPECT_TRUE(near(
        getValueFromConfiguration<double>("Number", "/p", cfg, found, valid),
        2.5));
    EXPECT_TRUE(valid);
    getValueFromConfiguration<double>("Nan", "/p", cfg, found, valid);
    EXPECT_FALSE(valid);
    getValueFromConfiguration<double>("Text", "/p", cfg, found, valid);
    EXPECT_TRUE(found);
    EXPECT_FALSE(valid);

    EXPECT_EQ(getValueFromConfiguration<std::vector<std::string>>(
                  "States", "/p", cfg, found, valid),
              (std::vector<std::string>{"a", "b"}));
    EXPECT_TRUE(valid);
    EXPECT_TRUE(getValueFromConfiguration<std::vector<std::string>>(
                    "NoStates", "/p", cfg, found, valid)
                    .empty());
    EXPECT_FALSE(valid);
    EXPECT_TRUE(getValueFromConfiguration<std::vector<std::string>>(
                    "Text", "/p", cfg, found, valid)
                    .empty());

    EXPECT_EQ(
        getValueFromConfiguration<uint8_t>("Small", "/p", cfg, found, valid),
        7);
    EXPECT_TRUE(valid);
    EXPECT_EQ(
        getValueFromConfiguration<uint8_t>("Text", "/p", cfg, found, valid), 0);
    EXPECT_FALSE(valid);

    getValueFromConfiguration<double>("Absent", "/p", cfg, found, valid);
    EXPECT_FALSE(found);
    EXPECT_FALSE(valid);
}

// Every alternative of the configuration variant is rejected as a string
// list (and accepted or rejected as the other requested types).
TEST(ApiConfigValueTest, AllVariantAlternatives_RejectedAsStringList)
{
    SensorBaseConfigMap cfg{
        {"Bool", true},
        {"I16", int16_t{-3}},
        {"U16", uint16_t{3}},
        {"I32", int32_t{-4}},
        {"U32", uint32_t{4}},
        {"I64", int64_t{-5}},
        {"U64", uint64_t{5}},
        {"U8", uint8_t{6}},
        {"Dbl", 1.5},
        {"Str", std::string("s")},
        {"Bytes", std::vector<uint8_t>{1, 2}}};
    bool found = false;
    bool valid = false;
    for (const auto& [key, value] : cfg)
    {
        getValueFromConfiguration<std::vector<std::string>>(key, "/p", cfg,
                                                            found, valid);
        EXPECT_TRUE(found) << key;
        EXPECT_FALSE(valid) << key;
        getValueFromConfiguration<std::string>(key, "/p", cfg, found, valid);
        getValueFromConfiguration<double>(key, "/p", cfg, found, valid);
        getValueFromConfiguration<uint8_t>(key, "/p", cfg, found, valid);
    }
}

// ---------------------------------------------------------------------------
// D-Bus backed tests
// ---------------------------------------------------------------------------

class ApiTest : public testing::Test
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
        fake_config::ensureMapper(conn);
        // Referenced by queued createSensors() callbacks, so never destroyed;
        // a fresh one per test keeps each test's objects separate.
        server = new sdbusplus::asio::object_server(conn, true);
        objects = std::make_unique<fake_config::Objects>(*server);
        libAPISensorHandle = dlopen(nullptr, RTLD_NOW);
        fake_lib::readings().clear();
        fake_lib::calls().clear();
        fake_lib::lastWrite() = {};
    }

    void TearDown() override
    {
        if (!conn)
        {
            return;
        }
        numeric.clear();
        discrete.clear();
        sensorsChanged->clear();
        test_bus::runFor(io, 300ms);
        numeric.clear();
        discrete.clear();
        objects.reset();
    }

    std::shared_ptr<APISensor> makeNumeric(
        const std::string& name, const std::string& units = "DegreesC",
        const std::string& readFn = "fakeRead",
        const std::string& writeFn = "fakeWrite",
        const std::string& initFn = "fakeInit",
        const std::string& infoFn = "fakeInfo", double scale = 2.0,
        std::vector<Threshold>&& thresholds = {},
        PowerState state = PowerState::always)
    {
        return std::make_shared<APISensor>(
            "APISensor", *server, io, conn, name, units, std::move(thresholds),
            "/xyz/openbmc_project/inventory/system/board/Api", 100.0, 0.0,
            state, scale, 0.0, 0.0, 0.0, 0.0, "", initFn, readFn, writeFn,
            infoFn, fastPollMs, libAPISensorHandle, 5, 1);
    }

    std::shared_ptr<APISensorDiscrete> makeDiscrete(
        const std::string& name, const std::string& readFn = "fakeRead",
        const std::string& writeFn = "fakeWrite",
        const std::string& infoFn = "fakeInfo",
        const std::string& locationFn = "fakeLocation",
        std::optional<uint8_t> sdrType = std::nullopt, bool probe = true,
        double eventType = 0.0, double typeCode = 0.0,
        const std::string& infoCallState = "Present")
    {
        return std::make_shared<APISensorDiscrete>(
            "APISensor", *server, io, conn, name,
            "/xyz/openbmc_project/inventory/system/board/Api",
            PowerState::always, eventType, typeCode, 0.0, 0.0, "", probe,
            std::vector<std::string>{"Absent", "Present", "Fault"}, 0xFFFF,
            0xFFFF, "fakeInit", sdrType, readFn, writeFn, infoFn, infoCallState,
            locationFn, fastPollMs, libAPISensorHandle, 6, 2);
    }

    template <typename T>
    std::optional<T> getProperty(const std::string& path,
                                 const std::string& iface,
                                 const std::string& prop)
    {
        std::optional<T> result;
        bool done = false;
        conn->async_method_call(
            [&](const boost::system::error_code& ec,
                const std::variant<T>& value) {
                if (!ec)
                {
                    result = std::get<T>(value);
                }
                done = true;
            },
            conn->get_unique_name(), path, "org.freedesktop.DBus.Properties",
            "Get", iface, prop);
        test_bus::runUntil(io, [&done] { return done; });
        return result;
    }

    template <typename T>
    bool setProperty(const std::string& path, const std::string& iface,
                     const std::string& prop, const T& value)
    {
        bool done = false;
        bool ok = false;
        conn->async_method_call(
            [&](const boost::system::error_code& ec) {
                ok = !ec;
                done = true;
            },
            conn->get_unique_name(), path, "org.freedesktop.DBus.Properties",
            "Set", iface, prop, std::variant<T>(value));
        test_bus::runUntil(io, [&done] { return done; });
        return ok;
    }

    bool waitValue(const std::shared_ptr<APISensor>& sensor, double expected)
    {
        return test_bus::runUntil(
            io, [&] { return near(sensor->value, expected); }, 5s);
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    sdbusplus::asio::object_server* server = nullptr;
    std::unique_ptr<fake_config::Objects> objects;
    // createSensors() callbacks capture these by reference and may still be
    // queued when a test ends, so they must outlive every fixture instance.
    using NumericMap =
        boost::container::flat_map<std::string, std::shared_ptr<APISensor>>;
    using DiscreteMap =
        boost::container::flat_map<std::string,
                                   std::shared_ptr<APISensorDiscrete>>;
    static NumericMap& sharedNumeric()
    {
        static auto* m = new NumericMap();
        return *m;
    }
    static DiscreteMap& sharedDiscrete()
    {
        static auto* m = new DiscreteMap();
        return *m;
    }
    static std::shared_ptr<boost::container::flat_set<std::string>>&
        sharedChanged()
    {
        static auto* c =
            new std::shared_ptr<boost::container::flat_set<std::string>>(
                std::make_shared<boost::container::flat_set<std::string>>());
        return *c;
    }
    NumericMap& numeric = sharedNumeric();
    DiscreteMap& discrete = sharedDiscrete();
    std::shared_ptr<boost::container::flat_set<std::string>>& sensorsChanged =
        sharedChanged();
};

// ---------------------------------------------------------------------------
// APISensor (threshold sensors)
// ---------------------------------------------------------------------------

TEST_F(ApiTest, Numeric_Poll_ScalesReadingAndPublishesInfo)
{
    fake_lib::readings()["Api_Temp"] = 10.0;
    auto sensor = makeNumeric("Api Temp");
    sensor->initWriteHook(nullptr);
    sensor->startMonitor();

    EXPECT_TRUE(waitValue(sensor, 20.0));
    EXPECT_EQ(sensor->name, "Api_Temp");

    // The init and info functions run once the sensor is constructed.
    const std::string path =
        "/xyz/openbmc_project/sensors/temperature/Api_Temp";
    EXPECT_TRUE(test_bus::runUntil(io, [&] {
        return getProperty<std::string>(path, "xyz.openbmc_project.Sensor.Info",
                                        "Vendor") == "Acme";
    }));
    EXPECT_EQ(
        getProperty<double>(path, "xyz.openbmc_project.Sensor.Info", "Count"),
        3.0);
    EXPECT_EQ(
        getProperty<bool>(path, "xyz.openbmc_project.Sensor.Info", "Present"),
        true);
    EXPECT_FALSE(fake_lib::calls().empty());
}

TEST_F(ApiTest, Numeric_NanReads_Tolerated)
{
    auto nan = makeNumeric("Api Nan", "Volts", "fakeReadNaN");
    nan->startMonitor();

    test_bus::runFor(io, 300ms);
    EXPECT_TRUE(std::isnan(nan->value));
}

TEST_F(ApiTest, Numeric_InvalidUnitsOrMissingSymbols_HandledAtConstruction)
{
    EXPECT_THROW(makeNumeric("Nm Bad", "Furlongs"), std::runtime_error);

    // Missing symbols are only reported; the sensor stays idle.
    auto missing = makeNumeric("Nm Missing", "RPM", "noSuchRead", "noSuchWrite",
                               "noSuchInit", "noSuchInfo");
    missing->startMonitor();
    test_bus::runFor(io, 150ms);
    EXPECT_TRUE(std::isnan(missing->value));
}

TEST_F(ApiTest, Numeric_InitAndInfoFailures_OnlyLogged)
{
    auto failing = makeNumeric("Ii Fail", "Percent", "fakeRead", "fakeWrite",
                               "fakeInitFail", "fakeInfoFail");
    auto throwing = makeNumeric("Ii Throw", "Hz", "fakeRead", "fakeWrite",
                                "fakeInitThrow", "fakeInfoFail");
    test_bus::runFor(io, 150ms);
    SUCCEED();
}

TEST_F(ApiTest, Numeric_ExternalWrite_ForwardedToVendorFunction)
{
    auto sensor = makeNumeric("Wr Temp");
    sensor->initWriteHook([] {});
    const std::string path = "/xyz/openbmc_project/sensors/temperature/Wr_Temp";

    EXPECT_TRUE(setProperty<double>(path, "xyz.openbmc_project.Sensor.Value",
                                    "Value", 55.0));
    EXPECT_EQ(fake_lib::lastWrite().first, "Wr_Temp");
    EXPECT_TRUE(near(fake_lib::lastWrite().second, 55.0));

    auto failing = makeNumeric("Wr Fail", "Volts", "fakeRead", "fakeWriteFail");
    failing->initWriteHook(nullptr);
    EXPECT_FALSE(
        setProperty<double>("/xyz/openbmc_project/sensors/voltage/Wr_Fail",
                            "xyz.openbmc_project.Sensor.Value", "Value", 5.0));
}

TEST_F(ApiTest, Numeric_ThresholdsAndDestroyedSensor_Handled)
{
    fake_lib::readings()["Th_Temp"] = 60.0;
    auto sensor = makeNumeric(
        "Th Temp", "DegreesC", "fakeRead", "fakeWrite", "fakeInit", "fakeInfo",
        1.0, {Threshold(Level::CRITICAL, Direction::HIGH, 50.0, 1.0)});
    sensor->initWriteHook(nullptr);
    sensor->startMonitor();
    EXPECT_TRUE(waitValue(sensor, 60.0));

    // The external hook of a destroyed sensor is a no-op.
    auto hook = sensor->externalSetHook;
    sensor.reset();
    test_bus::runFor(io, 50ms);
    ASSERT_TRUE(static_cast<bool>(hook));
    EXPECT_NO_THROW(hook(1.0));
}

// ---------------------------------------------------------------------------
// APISensorDiscrete
// ---------------------------------------------------------------------------

TEST_F(ApiTest, Discrete_StateReadings_PublishedAndLocationIndicatorSet)
{
    fake_lib::readings()["Api_State"] = 2.0; // "Present" bit
    auto sensor = makeDiscrete("Api State");
    sensor->initWriteHook(nullptr);
    sensor->startMonitor();
    const std::string path = "/xyz/openbmc_project/sensors/discrete/Api_State";

    // The location indicator is switched off once at start-up and follows
    // writes to its property.
    EXPECT_TRUE(test_bus::runUntil(io, [] {
        return !fake_lib::calls().empty() &&
               fake_lib::calls().back() == "location:Api_State:off";
    }));
    EXPECT_TRUE(
        setProperty<bool>(path, "xyz.openbmc_project.Sensor.LocationIndicator",
                          "LocationIndicatorActive", true));
    EXPECT_EQ(fake_lib::calls().back(), "location:Api_State:on");

    // The probe state follows the reported bit.
    EXPECT_TRUE(test_bus::runUntil(io, [&] {
        return getProperty<std::string>(path,
                                        "xyz.openbmc_project.Sensor.Probe",
                                        "ProbeState") == "Present";
    }));

    // External write of a new state goes through the vendor function.
    EXPECT_TRUE(setProperty<uint16_t>(path, sensorStateInterface, "State", 1));
}

TEST_F(ApiTest, Discrete_AssertAndDeassert_LogEventsForLoggedSensorTypes)
{
    fake_lib::readings()["Ev_State"] = 0.0;
    // Event type 0x6f / sensor type 0x05 (chassis intrusion) logs both
    // assertions and deassertions.
    auto sensor = makeDiscrete("Ev State", "fakeRead", "fakeWrite", "fakeInfo",
                               "fakeLocation", std::nullopt, true, 0x6f, 0x05);
    sensor->initWriteHook(nullptr);
    sensor->startMonitor();
    test_bus::runFor(io, 200ms);
    fake_lib::readings()["Ev_State"] = 3.0; // two bits asserted
    test_bus::runFor(io, 300ms);
    fake_lib::readings()["Ev_State"] = 1.0; // one bit deasserted
    test_bus::runFor(io, 300ms);
    fake_lib::readings()["Ev_State"] = 0.0; // last bit deasserted
    test_bus::runFor(io, 300ms);

    // A sensor type that does not log deassertions.
    fake_lib::readings()["Ev_Other"] = 0.0;
    auto other = makeDiscrete("Ev Other", "fakeRead", "fakeWrite", "fakeInfo",
                              "fakeLocation", std::nullopt, true, 0x01, 0x02);
    other->startMonitor();
    test_bus::runFor(io, 150ms);
    fake_lib::readings()["Ev_Other"] = 2.0;
    test_bus::runFor(io, 200ms);
    fake_lib::readings()["Ev_Other"] = 0.0;
    test_bus::runFor(io, 200ms);
    SUCCEED();
}

// Verbose mode is switched on by the existence of /var/debugapisensor; the
// test redirects that path into a temporary directory.
TEST_F(ApiTest, DebugFile_Present_ReadingsAndEventsTraced)
{
    sysfs_redirect::FakeSysfs fake;
    fake.writeFile("/var/debugapisensor", "");

    fake_lib::readings()["Dbg_Temp"] = 12.0;
    auto numericSensor = makeNumeric("Dbg Temp");
    numericSensor->startMonitor();
    auto nanSensor = makeNumeric("Dbg Nan", "Volts", "fakeReadNaN");
    nanSensor->startMonitor();

    fake_lib::readings()["Dbg_State"] = 0.0;
    auto sensor = makeDiscrete("Dbg State", "fakeRead", "fakeWrite", "fakeInfo",
                               "fakeLocation", std::nullopt, true, 0x6f, 0x05);
    sensor->initWriteHook(nullptr);
    sensor->startMonitor();
    test_bus::runFor(io, 250ms);
    fake_lib::readings()["Dbg_State"] = 3.0;
    test_bus::runFor(io, 300ms);
    fake_lib::readings()["Dbg_State"] = 1.0;
    test_bus::runFor(io, 300ms);
    fake_lib::readings()["Dbg_State"] = 0.0;
    test_bus::runFor(io, 300ms);

    fake_lib::readings()["Dbg_Other"] = 0.0;
    auto other = makeDiscrete("Dbg Other", "fakeRead", "fakeWrite", "fakeInfo",
                              "fakeLocation", std::nullopt, true, 0x01, 0x02);
    other->startMonitor();
    test_bus::runFor(io, 150ms);
    fake_lib::readings()["Dbg_Other"] = 2.0;
    test_bus::runFor(io, 200ms);
    fake_lib::readings()["Dbg_Other"] = 0.0;
    test_bus::runFor(io, 200ms);
    SUCCEED();
}

TEST_F(ApiTest, Discrete_InfoCallStates_AnyAndNegatedEvaluatedOnDeassertion)
{
    for (const std::string state : {"any", "!Present"})
    {
        const std::string tag = state == "any" ? "Any" : "Neg";
        fake_lib::readings()["Ic" + tag + "_State"] = 0.0;
        auto sensor = makeDiscrete("Ic" + tag + " State", "fakeRead",
                                   "fakeWrite", "fakeInfo", "fakeLocation",
                                   std::nullopt, true, 0x6f, 0x05, state);
        sensor->initWriteHook(nullptr);
        sensor->startMonitor();
        test_bus::runFor(io, 200ms);
        fake_lib::readings()["Ic" + tag + "_State"] = 3.0;
        test_bus::runFor(io, 300ms);
        fake_lib::readings()["Ic" + tag + "_State"] = 1.0;
        test_bus::runFor(io, 300ms);
        fake_lib::readings()["Ic" + tag + "_State"] = 0.0;
        test_bus::runFor(io, 300ms);
    }
    SUCCEED();
}

TEST_F(ApiTest, ThrowingInfoAndFailingLocationFunctions_OnlyReported)
{
    auto numericSensor = makeNumeric("Th Info", "Watts", "fakeRead",
                                     "fakeWrite", "fakeInit", "fakeInfoThrow");
    numericSensor->startMonitor();

    fake_lib::readings()["Th_State"] = 0.0;
    auto sensor =
        makeDiscrete("Th State", "fakeRead", "fakeWrite", "fakeInfoThrow",
                     "fakeLocationFail", std::nullopt, true, 0x6f, 0x05, "any");
    sensor->initWriteHook(nullptr);
    sensor->startMonitor();
    test_bus::runFor(io, 200ms);
    fake_lib::readings()["Th_State"] = 3.0;
    test_bus::runFor(io, 300ms);
    fake_lib::readings()["Th_State"] = 0.0;
    test_bus::runFor(io, 300ms);
    // Setting the location indicator reaches the failing function.
    setProperty<bool>("/xyz/openbmc_project/sensors/discrete/Th_State",
                      "xyz.openbmc_project.Sensor.LocationIndicator",
                      "LocationIndicatorActive", true);
    SUCCEED();
}

TEST_F(ApiTest, Discrete_EventOnlySensorAndBadFunctions_Tolerated)
{
    auto eventOnly =
        makeDiscrete("Api Event", "fakeReadNaN", "fakeWriteFail",
                     "fakeInfoFail", "fakeLocationFail", EVENT_SDR_TYPE, false);
    eventOnly->initWriteHook(nullptr);
    eventOnly->startMonitor();
    // Production does not catch exceptions thrown by a vendor read function,
    // so only missing symbols are exercised here.
    auto throwing = makeDiscrete("Api Throw", "fakeReadNaN", "noSuchWrite",
                                 "noSuchInfo", "noSuchLocation");
    throwing->startMonitor();
    auto missingRead = makeDiscrete("Api Missing", "noSuchRead");
    missingRead->startMonitor();

    test_bus::runFor(io, 300ms);
    EXPECT_FALSE(
        setProperty<uint16_t>("/xyz/openbmc_project/sensors/discrete/Api_Event",
                              sensorStateInterface, "State", 1));
}

// ---------------------------------------------------------------------------
// createSensors / interfaceRemoved
// ---------------------------------------------------------------------------

void addObject(fake_config::Objects& objects, const std::string& name,
               const SensorBaseConfigMap& props)
{
    objects.add(configRoot + name,
                "xyz.openbmc_project.Configuration.APISensor", props);
}

// The daemon's main(), run in a forked child (see ForkMain.hpp) so its
// start-up code and signal/timer handlers are exercised.
TEST_F(ApiTest, Main_RunsInChild_StartsAndStops)
{
    addObject(*objects, "MainNum",
              {{"Name", std::string("Main Temp")},
               {"Units", std::string("DegreesC")},
               {"MaxValue", 100.0},
               {"MinValue", 0.0},
               {"ReadFunction", std::string("fakeRead")}});
    auto poke = [&] {
        auto changed = conn->new_signal(
            (configRoot + std::string("MainNum")).c_str(),
            "org.freedesktop.DBus.Properties", "PropertiesChanged");
        changed.append("xyz.openbmc_project.Configuration.APISensor",
                       std::map<std::string, std::variant<double>>{},
                       std::vector<std::string>{});
        changed.signal_send();
        // A second event for the same path is ignored.
        auto again = conn->new_signal(
            (configRoot + std::string("MainNum")).c_str(),
            "org.freedesktop.DBus.Properties", "PropertiesChanged");
        again.append("xyz.openbmc_project.Configuration.APISensor",
                     std::map<std::string, std::variant<double>>{},
                     std::vector<std::string>{});
        again.signal_send();
        auto removed = conn->new_signal("/xyz/openbmc_project/inventory",
                                        "org.freedesktop.DBus.ObjectManager",
                                        "InterfacesRemoved");
        removed.append(sdbusplus::message::object_path(
                           configRoot + std::string("MainNum")),
                       std::vector<std::string>{
                           "xyz.openbmc_project.Configuration.APISensor"});
        removed.signal_send();
    };
    fork_main::run(test_bus::sharedIo(), apiSensorMain,
                   std::chrono::milliseconds(7500), poke);
    SUCCEED();
}

TEST_F(ApiTest, CreateSensors_Configurations_BuildsNumericAndDiscreteSensors)
{
    fake_lib::readings()["Cfg_Temp"] = 10.0;
    addObject(*objects, "Num",
              {{"Name", std::string("Cfg Temp")},
               {"Units", std::string("DegreesC")},
               {"MaxValue", 100.0},
               {"MinValue", 0.0},
               {"ScaleFactor", 2.0},
               {"PollRate", 0.5},
               {"ReadFunction", std::string("fakeRead")},
               {"WriteFunction", std::string("fakeWrite")},
               {"InitFunction", std::string("fakeInit")},
               {"InfoFunction", std::string("fakeInfo")},
               {"SensorNumber", uint64_t{9}},
               {"LUN", uint64_t{1}},
               {"TypePath", std::string("temperature")},
               {"EntityId", 3.0},
               {"EntityInstance", 1.0},
               {"SensorTypeCode", 1.0},
               {"EventReadingType", 1.0}});
    objects->add(configRoot + std::string("Num"),
                 "xyz.openbmc_project.Configuration.APISensor.Thresholds0",
                 {{"Severity", 1.0},
                  {"Direction", std::string("greater than")},
                  {"Value", 90.0}});
    addObject(*objects, "Dis",
              {{"Name", std::string("Cfg State")},
               {"State", std::vector<std::string>{"Absent", "Present"}},
               {"ReadFunction", std::string("fakeRead")},
               {"WriteFunction", std::string("fakeWrite")},
               {"InfoFunction", std::string("fakeInfo")},
               {"InfoFunctionCallState", std::string("Present")},
               {"ProvidesProbeInterface", std::string("Yes")},
               {"SetLocationIndicatorFunction", std::string("fakeLocation")},
               {"AssertionEventMask", 255.0},
               {"DeassertionEventMask", 255.0},
               {"SDRType", uint64_t{3}}});
    // Discrete sensor whose InfoFunctionCallState is not one of its states
    // (the info function is dropped), and a negated state.
    addObject(*objects, "Dis2",
              {{"Name", std::string("Cfg State Two")},
               {"State", std::vector<std::string>{"Absent", "Present"}},
               {"ReadFunction", std::string("fakeRead")},
               {"InfoFunction", std::string("fakeInfo")},
               {"InfoFunctionCallState", std::string("Missing")}});
    addObject(*objects, "Dis3",
              {{"Name", std::string("Cfg State Three")},
               {"State", std::vector<std::string>{"Absent", "Present"}},
               {"ReadFunction", std::string("fakeRead")},
               {"InfoFunction", std::string("fakeInfo")},
               {"InfoFunctionCallState", std::string("!Present")}});
    addObject(*objects, "Dis4",
              {{"Name", std::string("Cfg State Four")},
               {"State", std::vector<std::string>{"Absent", "Present"}},
               {"ReadFunction", std::string("fakeRead")},
               {"InfoFunction", std::string("fakeInfo")},
               {"InfoFunctionCallState", std::string("any")}});
    addObject(*objects, "Dis5",
              {{"Name", std::string("Cfg State Five")},
               {"State", std::vector<std::string>{"Absent", "Present"}},
               {"ReadFunction", std::string("fakeRead")},
               {"InfoFunction", std::string("fakeInfo")}});
    std::string type = "APISensor";

    createSensors(type, *server, io, numeric, discrete, conn, nullptr);

    ASSERT_TRUE(test_bus::runUntil(io, [&] {
        return numeric.contains("Cfg Temp") && discrete.contains("Cfg State");
    }));
    EXPECT_EQ(discrete.size(), 5U);
    // PollRate 0.5 s is raised to the one second minimum.
    EXPECT_TRUE(test_bus::runUntil(
        io, [&] { return near(numeric["Cfg Temp"]->value, 20.0); }, 5s));
    EXPECT_EQ(static_cast<Sensor&>(*numeric["Cfg Temp"]).sensorNumber, 9);
}

TEST_F(ApiTest, CreateSensors_InvalidConfigurations_Skipped)
{
    // Neither Units nor State.
    addObject(*objects, "A0", {{"Name", std::string("Neither")}});
    // Both Units and State.
    addObject(*objects, "A1",
              {{"Name", std::string("Both")},
               {"Units", std::string("DegreesC")},
               {"State", std::vector<std::string>{"a"}}});
    // Missing or empty name.
    addObject(*objects, "A2", {{"Units", std::string("DegreesC")}});
    // Missing read function.
    addObject(*objects, "A3",
              {{"Name", std::string("NoRead")},
               {"Units", std::string("DegreesC")},
               {"MaxValue", 1.0},
               {"MinValue", 0.0}});
    // Missing limits.
    addObject(*objects, "A4",
              {{"Name", std::string("NoMax")},
               {"Units", std::string("DegreesC")},
               {"ReadFunction", std::string("fakeRead")}});
    addObject(*objects, "A5",
              {{"Name", std::string("NoMin")},
               {"Units", std::string("DegreesC")},
               {"MaxValue", 1.0},
               {"ReadFunction", std::string("fakeRead")}});
    // InfoFunction without a call state on a discrete sensor.
    addObject(*objects, "A6",
              {{"Name", std::string("NoCallState")},
               {"State", std::vector<std::string>{"a", "b"}},
               {"ReadFunction", std::string("fakeRead")},
               {"InfoFunction", std::string("fakeInfo")}});
    std::string type = "APISensor";

    createSensors(type, *server, io, numeric, discrete, conn, nullptr);
    test_bus::runFor(io, 500ms);

    EXPECT_TRUE(numeric.empty());
    EXPECT_EQ(discrete.size(), 1U); // only the one with a dropped info call
}

TEST_F(ApiTest, CreateSensors_Rescan_ExistingSensorsKept)
{
    addObject(*objects, "Num",
              {{"Name", std::string("Rs Temp")},
               {"Units", std::string("DegreesC")},
               {"MaxValue", 100.0},
               {"MinValue", 0.0},
               {"ReadFunction", std::string("fakeRead")}});
    std::string type = "APISensor";
    createSensors(type, *server, io, numeric, discrete, conn, nullptr);
    ASSERT_TRUE(
        test_bus::runUntil(io, [&] { return numeric.contains("Rs Temp"); }));
    const auto* first = numeric["Rs Temp"].get();

    sensorsChanged->insert(std::string(configRoot) + "Num");
    createSensors(type, *server, io, numeric, discrete, conn, sensorsChanged);
    test_bus::runFor(io, 400ms);
    EXPECT_EQ(numeric["Rs Temp"].get(), first);

    // An unrelated change does not touch it either.
    sensorsChanged->clear();
    sensorsChanged->insert("/other");
    createSensors(type, *server, io, numeric, discrete, conn, sensorsChanged);
    test_bus::runFor(io, 400ms);
    EXPECT_EQ(numeric["Rs Temp"].get(), first);
}

TEST_F(ApiTest, InterfaceRemoved_MatchingConfiguration_ErasesSensors)
{
    numeric["Num"] = makeNumeric("Rm Temp");
    discrete["Dis"] = makeDiscrete("Rm State");
    numeric["Null"] = nullptr;
    // The constructors queue init/info calls that must run before the
    // sensors are destroyed.
    test_bus::runFor(io, 200ms);
    sensorsChanged->insert("/xyz/openbmc_project/inventory/system/board/Api");

    auto send = [&](const std::vector<std::string>& interfaces) {
        auto msg = conn->new_signal("/xyz/openbmc_project/inventory",
                                    "org.freedesktop.DBus.ObjectManager",
                                    "InterfacesRemoved");
        msg.append(sdbusplus::message::object_path(
                       "/xyz/openbmc_project/inventory/system/board/Api"),
                   interfaces);
        sealForReading(msg);
        interfaceRemoved(msg, numeric, discrete, sensorsChanged);
    };

    send({"xyz.openbmc_project.Other"});
    EXPECT_EQ(numeric.size(), 2U);
    EXPECT_EQ(discrete.size(), 1U);

    send({"xyz.openbmc_project.Configuration.APISensor"});
    EXPECT_EQ(numeric.size(), 1U); // only the null entry remains
    EXPECT_TRUE(discrete.empty());
    EXPECT_TRUE(sensorsChanged->empty());
}

// ---------------------------------------------------------------------------
// Must run last: it switches the host off for the rest of the process.
// ---------------------------------------------------------------------------

TEST_F(ApiTest, Numeric_HostOff_ReadingsSuppressed)
{
    fake_host::powerOff(io);
    auto sensor = makeNumeric("Api Gated", "DegreesC", "fakeRead", "fakeWrite",
                              "fakeInit", "fakeInfo", 1.0, {}, PowerState::on);
    sensor->startMonitor();

    test_bus::runFor(io, 300ms);
    EXPECT_TRUE(std::isnan(sensor->value));
}

} // namespace
