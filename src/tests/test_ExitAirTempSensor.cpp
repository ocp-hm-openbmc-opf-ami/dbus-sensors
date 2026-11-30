#include "ForkMain.hpp"
#include "SensorPaths.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"
#include "VariantVisitors.hpp"
#include "sensor.hpp"

#include <boost/algorithm/string/replace.hpp>
#include <boost/asio/error.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/container/flat_map.hpp>
#include <boost/system/error_code.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus.hpp>
#include <sdbusplus/bus/match.hpp>
#include <sdbusplus/exception.hpp>
#include <sdbusplus/message.hpp>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <initializer_list>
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

// Pull the production translation unit in so its file-static helpers
// (setMaxPWM, loadVariantPathArray, cfmSensors) are reachable. Its main()
// is renamed so that it does not clash with gtest_main; it is never called
// because it blocks in io.run() on the system bus.
// Renaming main() drops its implicit "return 0"; silence -Wreturn-type for
// the included production file only.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#define main exitAirMain
#include "../exit-air/ExitAirTempSensor.cpp"
#undef main
#pragma GCC diagnostic pop

namespace
{

using namespace std::chrono_literals;

using thresholds::Direction;
using thresholds::Level;
using thresholds::Threshold;
using SignalValues = std::map<std::string, std::variant<double, int64_t>>;
using DbusIface = std::shared_ptr<sdbusplus::asio::dbus_interface>;

constexpr const char* hostRunning =
    "xyz.openbmc_project.State.Host.HostState.Running";
constexpr const char* hostOff = "xyz.openbmc_project.State.Host.HostState.Off";
constexpr const char* chassisOn =
    "xyz.openbmc_project.State.Chassis.PowerState.On";
constexpr const char* osStandby =
    "xyz.openbmc_project.State.OperatingSystem.Status.OSStatus.Standby";
constexpr const char* hwmonTempService = "xyz.openbmc_project.HwmonTempSensor";
constexpr const char* pwmLimitPath = "/xyz/openbmc_project/control/pwm_limit";
constexpr const char* pwmLimitIface = "xyz.openbmc_project.Control.PWMLimit";
constexpr const char* maxCfmPath = "/xyz/openbmc_project/control/MaxCFM";
constexpr const char* inletPath =
    "/xyz/openbmc_project/sensors/temperature/Front_Panel_Temp";
constexpr const char* fan1Path = "/xyz/openbmc_project/sensors/fan_tach/Fan_1";
constexpr const char* fan2Path = "/xyz/openbmc_project/sensors/fan_tach/Fan_2";
constexpr const char* fanZeroPath =
    "/xyz/openbmc_project/sensors/fan_tach/Fan_Zero";
constexpr const char* ps1Path =
    "/xyz/openbmc_project/sensors/power/PS1_Input_Power";
constexpr const char* ps2NanPath =
    "/xyz/openbmc_project/sensors/power/PS2_Input_Power";
constexpr const char* ps3MissingPath =
    "/xyz/openbmc_project/sensors/power/PS3_Input_Power";
constexpr const char* totalPowerPath =
    "/xyz/openbmc_project/sensors/power/Total_Power";
constexpr const char* cfmConfigPath =
    "/xyz/openbmc_project/inventory/system/board/Test_Board/CFM";
constexpr const char* exitConfigPath =
    "/xyz/openbmc_project/inventory/system/board/Test_Board/Exit_Air";
constexpr const char* fanPidPath =
    "/xyz/openbmc_project/settings/fanctrl/zone0/Fan_PID";
constexpr const char* tempPidPath =
    "/xyz/openbmc_project/settings/fanctrl/zone0/Temp_PID";
constexpr const char* roPidPath =
    "/xyz/openbmc_project/settings/fanctrl/zone0/RO_Fan_PID";
constexpr const char* missingPidPath =
    "/xyz/openbmc_project/settings/fanctrl/zone0/Missing_PID";

constexpr uint16_t noSensorNumber = 0;
constexpr uint8_t noLun = 0;
constexpr double inletDefault = 25.0;
constexpr double psuPower = 300.0;
constexpr double tachMax = 10000.0;
// Fan_1 at 5000 of 10000 RPM with the CFM coefficients used below:
// Ci = 0.5 + 0.5 * (50 - 20) / 60 = 0.75, CFM = 0.75 * 100 * 50 / 100.
constexpr double cfmAtHalfSpeed = 37.5;

// One io_context/connection/object_server for the whole binary
// (see TestBus.hpp); the fakes below live as long as the process.
boost::asio::io_context* testIo = nullptr;
std::shared_ptr<sdbusplus::asio::connection> testConn;
sdbusplus::asio::object_server* testServer = nullptr;
std::vector<DbusIface> fakeIfaces;
std::vector<DbusIface> testIfaces;
DbusIface hostIface;

// Fake service state, reset before each test.
GetSubTreeType pidTree;
GetSubTreeType configTree;
bool powerTreeEnabled = true;
bool mapperFails = false;
int mapperCalls = 0;
double inletValue = inletDefault;
bool inletFails = false;
int inletGets = 0;

// Sensors whose lifetime outlives a single statement in a test.
std::shared_ptr<ExitAirTempSensor> createdExit;
std::shared_ptr<ExitAirTempSensor> victimExit;

// Setter that makes a fake property writable over D-Bus.
bool writable(const double& req, double& old)
{
    old = req;
    return true;
}

bool approxEq(double lhs, double rhs)
{
    return std::abs(lhs - rhs) < 1e-6;
}

bool runUntil(const std::function<bool()>& pred,
              std::chrono::milliseconds timeout = 5s)
{
    return test_bus::runUntil(*testIo, pred, timeout);
}

void runFor(std::chrono::milliseconds duration)
{
    test_bus::runFor(*testIo, duration);
}

std::string owner()
{
    return testConn->get_unique_name();
}

GetSubTreeType powerTree()
{
    const std::string me = owner();
    std::vector<std::string> ifaces{sensorValueInterface};
    return {{ps1Path, {{me, ifaces}}},
            {ps2NanPath, {{me, ifaces}}},
            {ps3MissingPath, {{me, ifaces}}},
            {totalPowerPath, {{me, ifaces}}},
            {"NoSlashPath", {{me, ifaces}}},
            {"/xyz/openbmc_project/sensors/power/PS4_Input_Power", {}}};
}

// Emits Sensor.Value PropertiesChanged from any path, whether or not an
// object is hosted there.
void emitValue(const std::string& path, const SignalValues& values)
{
    auto msg = testConn->new_signal(
        path.c_str(), "org.freedesktop.DBus.Properties", "PropertiesChanged");
    msg.append(std::string(sensorValueInterface), values,
               std::vector<std::string>{});
    msg.signal_send();
}

template <typename T>
std::optional<T> getProperty(const std::string& path, const std::string& iface,
                             const std::string& prop)
{
    using State = std::pair<bool, std::optional<T>>;
    auto state = std::make_shared<State>(false, std::nullopt);
    testConn->async_method_call(
        [state](const boost::system::error_code& ec,
                const std::variant<T>& result) {
            if (!ec)
            {
                state->second = std::get<T>(result);
            }
            state->first = true;
        },
        owner(), path, "org.freedesktop.DBus.Properties", "Get", iface, prop);
    runUntil([&state] { return state->first; });
    return state->second;
}

std::optional<uint64_t> pwmLimit()
{
    return getProperty<uint64_t>(pwmLimitPath, pwmLimitIface, "Limit");
}

std::optional<double> pidOutLimit(const std::string& path)
{
    return getProperty<double>(path, pidConfigurationType, "OutLimitMax");
}

template <typename Fn>
DbusIface addTestIface(const std::string& path, const std::string& name,
                       Fn&& registerProps)
{
    auto iface = testServer->add_interface(path, name);
    registerProps(*iface);
    iface->initialize();
    testIfaces.push_back(iface);
    return iface;
}

void hostPowerState()
{
    hostIface = testServer->add_interface(power::path, power::interface);
    hostIface->register_property(power::property, std::string(hostRunning));
    hostIface->initialize();

    auto postIface = testServer->add_interface(post::path, post::interface);
    postIface->register_property(post::property, std::string(osStandby));
    postIface->initialize();

    auto chassisIface =
        testServer->add_interface(chassis::path, chassis::interface);
    chassisIface->register_property(chassis::property, std::string(chassisOn));
    chassisIface->initialize();

    fakeIfaces.push_back(postIface);
    fakeIfaces.push_back(chassisIface);
}

void hostMapper()
{
    auto mapperIface =
        testServer->add_interface(mapper::path, mapper::interface);
    mapperIface->register_method(
        mapper::subtree,
        [](const std::string&, int32_t,
           const std::vector<std::string>& ifaces) -> GetSubTreeType {
            ++mapperCalls;
            if (mapperFails)
            {
                throw sdbusplus::exception::SdBusError(EIO, "fake mapper");
            }
            if (ifaces.empty())
            {
                return {};
            }
            if (ifaces[0] == pidConfigurationType)
            {
                return pidTree;
            }
            if (ifaces[0] == sensorValueInterface)
            {
                return powerTreeEnabled ? powerTree() : GetSubTreeType{};
            }
            if (ifaces[0].starts_with("xyz.openbmc_project.Configuration."))
            {
                return configTree;
            }
            return {};
        });
    mapperIface->initialize();
    fakeIfaces.push_back(mapperIface);
}

void hostSensors()
{
    auto nopSet = [](const double& req, double& old) {
        old = req;
        return true;
    };
    auto addTach = [](const std::string& path, double maxValue) {
        auto iface = testServer->add_interface(path, sensorValueInterface);
        iface->register_property("Value", 0.0);
        iface->register_property("MaxValue", maxValue);
        iface->register_property("MinValue", 0.0);
        iface->initialize();
        fakeIfaces.push_back(iface);
    };
    addTach(fan1Path, tachMax);
    addTach(fanZeroPath, 0.0);

    auto inlet = testServer->add_interface(inletPath, sensorValueInterface);
    inlet->register_property("Value", inletDefault, nopSet, [](const double&) {
        ++inletGets;
        if (inletFails)
        {
            throw sdbusplus::exception::SdBusError(ENODEV, "fake inlet");
        }
        return inletValue;
    });
    inlet->initialize();
    fakeIfaces.push_back(inlet);

    auto ps1 = testServer->add_interface(ps1Path, sensorValueInterface);
    ps1->register_property("Value", psuPower, nopSet, [](const double&) {
        if (victimExit)
        {
            // Destroy the sensor before this Get reply is processed.
            boost::asio::post(*testIo, [] { victimExit.reset(); });
        }
        return psuPower;
    });
    ps1->initialize();
    fakeIfaces.push_back(ps1);

    auto ps2 = testServer->add_interface(ps2NanPath, sensorValueInterface);
    ps2->register_property("Value", std::numeric_limits<double>::quiet_NaN());
    ps2->initialize();
    fakeIfaces.push_back(ps2);
}

std::shared_ptr<CFMSensor> makeCfm(
    const std::string& name, std::shared_ptr<ExitAirTempSensor>& parentSensor,
    std::vector<std::string> tachNames,
    std::vector<Threshold> thresholdData = {})
{
    auto cfm = std::make_shared<CFMSensor>(
        testConn, name, cfmConfigPath, *testServer, std::move(thresholdData),
        parentSensor, noSensorNumber, noLun);
    cfm->tachs = std::move(tachNames);
    cfm->c1 = 0.5;
    cfm->c2 = 1.0;
    cfm->maxCFM = 100.0;
    cfm->tachMinPercent = 20.0;
    cfm->tachMaxPercent = 80.0;
    return cfm;
}

// Creates a CFM sensor on Fan_1 and drives it to cfmAtHalfSpeed.
std::shared_ptr<CFMSensor> startCfm(
    const std::string& name, std::shared_ptr<ExitAirTempSensor>& parentSensor,
    bool registerGlobally = true)
{
    auto cfm = makeCfm(name, parentSensor, {"Fan_1"});
    cfm->setupMatches();
    if (registerGlobally)
    {
        cfmSensors.push_back(cfm);
    }
    emitValue(fan1Path, {{"Value", 5000.0}});
    EXPECT_TRUE(
        runUntil([&cfm] { return approxEq(cfm->value, cfmAtHalfSpeed); }));
    return cfm;
}

// QMin 25 / QMax 50 put cfmAtHalfSpeed mid-range: PowerFactor 1.5.
std::shared_ptr<ExitAirTempSensor> makeExit(
    const std::string& name, std::vector<Threshold> thresholdData = {})
{
    auto exitSensor = std::make_shared<ExitAirTempSensor>(
        testConn, name, exitConfigPath, *testServer, std::move(thresholdData),
        noSensorNumber, noLun);
    exitSensor->powerFactorMin = 1.0;
    exitSensor->powerFactorMax = 2.0;
    exitSensor->qMin = 25.0;
    exitSensor->qMax = 50.0;
    exitSensor->alphaS = 10.0;
    exitSensor->alphaF = 10.0;
    return exitSensor;
}

// The first successful calculation of a sensor instance is not averaged, and
// it only succeeds once CFM, inlet and power inputs are all present, so
// polling cannot freeze a partial result.
bool pollExit(ExitAirTempSensor& exitSensor, double expected)
{
    return runUntil([&exitSensor, expected] {
        exitSensor.updateReading();
        return exitSensor.value == expected;
    });
}

// Waits for the inlet Get issued by setupMatches() plus the mapper/power
// round trips that run in parallel.
void waitForExitInputs(int inletGetsBefore)
{
    EXPECT_TRUE(
        runUntil([inletGetsBefore] { return inletGets > inletGetsBefore; }));
    runFor(300ms);
}

std::string temperaturePath(const Sensor& s)
{
    return "/xyz/openbmc_project/sensors/temperature/" + s.name;
}

std::string airflowPath(const Sensor& s)
{
    return "/xyz/openbmc_project/sensors/airflow/" + s.name;
}

class ExitAirTest : public testing::Test
{
  protected:
    static void SetUpTestSuite()
    {
        if (testIo != nullptr)
        {
            return;
        }
        testIo = &test_bus::sharedIo();
        testConn = test_bus::sharedConnection();
        if (!testConn)
        {
            return;
        }
        // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
        testServer = new sdbusplus::asio::object_server(testConn);
        for (const char* busName :
             {power::busname, chassis::busname, mapper::busName, settingsDaemon,
              hwmonTempService})
        {
            test_bus::requestName(*testConn, busName);
        }
        hostPowerState();
        hostMapper();
        hostSensors();
        // Sensors read with PowerState::on; bind the power match to the
        // shared connection before any sensor is constructed.
        setupPowerMatch(testConn);
        runUntil([] { return isPowerOn(); });
    }

    void SetUp() override
    {
        if (!testConn)
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        pidTree.clear();
        configTree.clear();
        powerTreeEnabled = true;
        mapperFails = false;
        inletValue = inletDefault;
        inletFails = false;
        ASSERT_TRUE(isPowerOn());
    }

    void TearDown() override
    {
        if (!testConn)
        {
            return;
        }
        cfmSensors.clear();
        createdExit.reset();
        victimExit.reset();
        for (const auto& iface : testIfaces)
        {
            testServer->remove_interface(iface);
        }
        testIfaces.clear();
        // Drain replies still in flight for destroyed sensors.
        runFor(100ms);
    }
};

// ---------------------------------------------------------------------------
// Pure helpers
// ---------------------------------------------------------------------------

TEST(ExitAirConfigTest, LoadVariantPathArray_SpacesInNames_Replaced)
{
    SensorBaseConfigMap cfg;
    cfg["Tachs"] = std::vector<std::string>{"Fan 1", "Sys Fan  2", "Fan_3"};
    std::vector<std::string> out;

    loadVariantPathArray(cfg, "Tachs", out);

    EXPECT_EQ(out, (std::vector<std::string>{"Fan_1", "Sys_Fan__2", "Fan_3"}));
}

TEST(ExitAirConfigTest, LoadVariantPathArray_MissingKey_ThrowsInvalidArgument)
{
    SensorBaseConfigMap cfg;
    std::vector<std::string> out{"keep"};

    EXPECT_THROW(loadVariantPathArray(cfg, "Tachs", out),
                 std::invalid_argument);
    EXPECT_EQ(out, std::vector<std::string>{"keep"});
}

TEST(ExitAirConfigTest, LoadVariantPathArray_WrongType_ThrowsBadVariantAccess)
{
    SensorBaseConfigMap cfg;
    cfg["Tachs"] = std::string("Fan 1");
    std::vector<std::string> out;

    EXPECT_THROW(loadVariantPathArray(cfg, "Tachs", out),
                 std::bad_variant_access);
}

// ---------------------------------------------------------------------------
// CFMSensor
// ---------------------------------------------------------------------------

// The daemon's main(), run in a forked child (see ForkMain.hpp) so its
// start-up code and signal/timer handlers are exercised.
TEST_F(ExitAirTest, Main_RunsInChild_StartsAndStops)
{
    fork_main::run(test_bus::sharedIo(), exitAirMain,
                   std::chrono::milliseconds(6500), [] {
                       for (const char* type : monitorTypes)
                       {
                           fork_main::pokeConfig(type);
                       }
                   });
    SUCCEED();
}

TEST_F(ExitAirTest, GetMaxRpm_VariousLimits_ReturnsLowestFittingPwm)
{
    std::shared_ptr<ExitAirTempSensor> noParent;
    auto cfm = makeCfm("CFM MaxRpm", noParent, {"Fan_1"});

    // A zero limit means "no limit".
    EXPECT_EQ(cfm->getMaxRpm(0), 100U);
    // Full speed (100 CFM) already fits.
    EXPECT_EQ(cfm->getMaxRpm(200), 100U);
    // Interpolated region: 67 * (0.5 + 0.5 * 47 / 60) = 59.7 <= 60.
    EXPECT_EQ(cfm->getMaxRpm(60), 67U);
    // Below TachMinPercent Ci = C1: 10 * 0.5 = 5 <= 5.
    EXPECT_EQ(cfm->getMaxRpm(5), 10U);

    // A C1 so large that only 0% fits drives the PWM down to zero.
    cfm->c1 = 2.0;
    EXPECT_EQ(cfm->getMaxRpm(1), 0U);
}

TEST_F(ExitAirTest, CreateMaxCFMIface_TwoTachs_PublishesTotalCfm)
{
    std::shared_ptr<ExitAirTempSensor> noParent;
    auto cfm = makeCfm("CFM Max Iface", noParent, {"Fan_1", "Fan_2"});

    cfm->createMaxCFMIface();

    // C2 (1.0) * MaxCFM (100) * 2 tachs.
    EXPECT_EQ(getProperty<double>(maxCfmPath, cfmSettingIface, "Limit"), 200.0);
    EXPECT_EQ(getProperty<std::string>(airflowPath(*cfm), sensorValueInterface,
                                       "Unit"),
              std::string(sensor_paths::unitCFM));
    EXPECT_EQ(cfm->name, "CFM_Max_Iface");
}

TEST_F(ExitAirTest, UpdateReading_TachSignals_ComputesCfmAndThresholds)
{
    std::shared_ptr<ExitAirTempSensor> noParent;
    auto cfm = makeCfm("CFM Tach", noParent, {"Fan_1", "Fan_2"},
                       {Threshold(Level::CRITICAL, Direction::HIGH, 80.0)});
    const std::string critIface = thresholds::getInterface(Level::CRITICAL);
    cfm->setupMatches();

    // No settings object: the PWM limit defaults to 100%.
    ASSERT_TRUE(runUntil([] { return pwmLimit() == 100U; }));

    // First reading fetches the tach range, Fan_2 has no reading yet.
    emitValue(fan1Path, {{"Value", 5000.0}});
    ASSERT_TRUE(
        runUntil([&cfm] { return approxEq(cfm->value, cfmAtHalfSpeed); }));
    EXPECT_EQ(
        getProperty<bool>(airflowPath(*cfm), critIface, "CriticalAlarmHigh"),
        false);

    // Above TachMaxPercent Ci = C2: 1.0 * 100 * 90 / 100.
    emitValue(fan1Path, {{"Value", 9000.0}});
    ASSERT_TRUE(runUntil([&cfm] { return approxEq(cfm->value, 90.0); }));
    EXPECT_EQ(
        getProperty<bool>(airflowPath(*cfm), critIface, "CriticalAlarmHigh"),
        true);

    // Below TachMinPercent Ci = C1: 0.5 * 100 * 10 / 100.
    emitValue(fan1Path, {{"Value", 1000.0}});
    ASSERT_TRUE(runUntil([&cfm] { return approxEq(cfm->value, 5.0); }));
    EXPECT_EQ(
        getProperty<bool>(airflowPath(*cfm), critIface, "CriticalAlarmHigh"),
        false);

    // At TachMinPercent the interpolation yields C1: 0.5 * 100 * 20 / 100.
    emitValue(fan1Path, {{"Value", 2000.0}});
    ASSERT_TRUE(runUntil([&cfm] { return approxEq(cfm->value, 10.0); }));

    // NaN readings and signals without Value are ignored.
    emitValue(fan1Path, {{"Value", std::numeric_limits<double>::quiet_NaN()}});
    emitValue(fan1Path, {{"MaxValue", 1.0}});
    runFor(200ms);
    EXPECT_TRUE(approxEq(cfm->value, 10.0));

    // Integer readings are accepted.
    emitValue(fan1Path, {{"Value", int64_t{5000}}});
    ASSERT_TRUE(
        runUntil([&cfm] { return approxEq(cfm->value, cfmAtHalfSpeed); }));

    // A stopped fan contributes nothing.
    emitValue(fan1Path, {{"Value", 0.0}});
    ASSERT_TRUE(runUntil([&cfm] { return approxEq(cfm->value, 0.0); }));
    EXPECT_EQ(
        getProperty<double>(airflowPath(*cfm), sensorValueInterface, "Value"),
        0.0);

    // Fan_2 is not hosted, so its range lookup fails and the CFM can no
    // longer be calculated.
    emitValue(fan2Path, {{"Value", 3000.0}});
    emitValue(fan1Path, {{"Value", 5000.0}});
    EXPECT_TRUE(runUntil([&cfm] { return std::isnan(cfm->value); }));
}

TEST_F(ExitAirTest, UpdateReading_TachMaxZero_CfmUnavailable)
{
    addTestIface(cfmSettingPath, cfmSettingIface,
                 [](sdbusplus::asio::dbus_interface& iface) {
                     iface.register_property("Limit", 10.0);
                 });
    std::shared_ptr<ExitAirTempSensor> noParent;
    auto cfm = makeCfm("CFM Zero", noParent, {"Fan_1", "Fan_Zero"});
    cfm->setupMatches();
    cfmSensors.push_back(cfm);

    // A limit below the 50 CFM system minimum is ignored.
    ASSERT_TRUE(runUntil([] { return pwmLimit() == 100U; }));

    emitValue(fan1Path, {{"Value", 5000.0}});
    ASSERT_TRUE(
        runUntil([&cfm] { return approxEq(cfm->value, cfmAtHalfSpeed); }));

    // MaxValue 0 would divide by zero.
    emitValue(fanZeroPath, {{"Value", 100.0}});
    EXPECT_TRUE(runUntil([&cfm] { return std::isnan(cfm->value); }));

    // The exit air sensor cannot get a total CFM either.
    auto exitSensor = makeExit("Exit Air Zero");
    exitSensor->updateReading();
    EXPECT_TRUE(std::isnan(exitSensor->value));
}

TEST_F(ExitAirTest, SetupMatches_CfmLimitSetting_LimitsPwmAndPids)
{
    const std::string me = owner();
    const std::vector<std::string> pidIfaces{pidConfigurationType};
    pidTree = {{fanPidPath, {{me, pidIfaces}}},
               {tempPidPath, {{me, pidIfaces}}},
               {roPidPath, {{me, pidIfaces}}},
               {missingPidPath, {{me, pidIfaces}}},
               // An empty owner list stops the walk.
               {"/xyz/openbmc_project/settings/fanctrl/zone0/Empty", {}}};
    addTestIface(fanPidPath, pidConfigurationType,
                 [](sdbusplus::asio::dbus_interface& iface) {
                     iface.register_property("Class", std::string("fan"));
                     iface.register_property("OutLimitMax", 0.0, writable);
                 });
    addTestIface(tempPidPath, pidConfigurationType,
                 [](sdbusplus::asio::dbus_interface& iface) {
                     iface.register_property("Class", std::string("temp"));
                     iface.register_property("OutLimitMax", 0.0, writable);
                 });
    addTestIface(roPidPath, pidConfigurationType,
                 [](sdbusplus::asio::dbus_interface& iface) {
                     iface.register_property("Class", std::string("fan"));
                     iface.register_property("OutLimitMax", 0.0);
                 });
    auto settings = addTestIface(cfmSettingPath, cfmSettingIface,
                                 [](sdbusplus::asio::dbus_interface& iface) {
                                     iface.register_property("Limit", 60.0);
                                     iface.register_property("Other", 0.0);
                                 });

    std::shared_ptr<ExitAirTempSensor> noParent;
    auto cfm = makeCfm("CFM Limit", noParent, {"Fan_1"});
    cfm->setupMatches();

    // 60 CFM -> 67% PWM, pushed to every "fan" class PID.
    ASSERT_TRUE(runUntil([] { return pwmLimit() == 67U; }));
    ASSERT_TRUE(runUntil([] { return pidOutLimit(fanPidPath) == 67.0; }));
    EXPECT_EQ(pidOutLimit(tempPidPath), 0.0);
    EXPECT_EQ(pidOutLimit(roPidPath), 0.0);

    // Unrelated properties and illegal limits are ignored.
    settings->set_property("Other", 1.0);
    settings->set_property("Limit", 30.0);
    runFor(200ms);
    EXPECT_EQ(pwmLimit(), 67U);

    // Zero removes the limit.
    settings->set_property("Limit", 0.0);
    ASSERT_TRUE(runUntil([] { return pwmLimit() == 100U; }));
    ASSERT_TRUE(runUntil([] { return pidOutLimit(fanPidPath) == 100.0; }));

    settings->set_property("Limit", 60.0);
    EXPECT_TRUE(runUntil([] { return pwmLimit() == 67U; }));
    EXPECT_TRUE(runUntil([] { return pidOutLimit(fanPidPath) == 67.0; }));
}

TEST_F(ExitAirTest, SetMaxPWM_MapperFailsThenSucceeds_OnlySecondApplied)
{
    pidTree = {{fanPidPath, {{owner(), {pidConfigurationType}}}}};
    addTestIface(fanPidPath, pidConfigurationType,
                 [](sdbusplus::asio::dbus_interface& iface) {
                     iface.register_property("Class", std::string("fan"));
                     iface.register_property("OutLimitMax", 0.0, writable);
                 });

    mapperFails = true;
    const int callsBefore = mapperCalls;
    setMaxPWM(testConn, 42.0);
    ASSERT_TRUE(runUntil([callsBefore] { return mapperCalls > callsBefore; }));
    runFor(200ms);
    EXPECT_EQ(pidOutLimit(fanPidPath), 0.0);

    mapperFails = false;
    setMaxPWM(testConn, 42.0);
    EXPECT_TRUE(runUntil([] { return pidOutLimit(fanPidPath) == 42.0; }));
}

TEST_F(ExitAirTest, CfmSetupMatches_SensorDestroyedEarly_NoLimitPublished)
{
    std::shared_ptr<ExitAirTempSensor> noParent;
    auto cfm = makeCfm("CFM Weak", noParent, {"Fan_1"});
    cfm->setupMatches();
    cfm->addTachRanges(owner(), fan1Path);
    cfm.reset();
    runFor(300ms);

    // The settings reply arrived after destruction: no PWM limit published.
    EXPECT_FALSE(pwmLimit().has_value());
}

// ---------------------------------------------------------------------------
// ExitAirTempSensor
// ---------------------------------------------------------------------------

TEST_F(ExitAirTest, UpdateReading_CfmParentAndSignals_ComputesExitTemp)
{
    auto exitSensor = makeExit(
        "Exit Air Temp", {Threshold(Level::CRITICAL, Direction::HIGH, 60.0)});
    const std::string critIface = thresholds::getInterface(Level::CRITICAL);
    auto cfm = startCfm("CFM Parent", exitSensor);
    exitSensor->setupMatches();

    // Texit = 25 + 1.76 * (300 W * 1.5) * 1.14 / 37.5 = 49.08
    ASSERT_TRUE(pollExit(*exitSensor, 49.0));
    EXPECT_EQ(getProperty<std::string>(temperaturePath(*exitSensor),
                                       sensorValueInterface, "Unit"),
              std::string(sensor_paths::unitDegreesC));
    EXPECT_EQ(getProperty<bool>(temperaturePath(*exitSensor), critIface,
                                "CriticalAlarmHigh"),
              false);

    // Inlet and PSU signals are tracked; non-PSU power sensors are not.
    emitValue(inletPath, {{"Value", 30.0}});
    emitValue(ps1Path, {{"Value", 600.0}});
    emitValue(totalPowerPath, {{"Value", 1000.0}});
    // Readings within one second are not averaged in yet; wait for the
    // exponential filter (alpha 10/s, capped at 1) to take the new value.
    runFor(1200ms);
    exitSensor->updateReading();
    // 30 + 1.76 * (600 W * 1.5) * 1.14 / 37.5 = 78.15
    EXPECT_EQ(exitSensor->value, 78.0);
    EXPECT_EQ(getProperty<double>(temperaturePath(*exitSensor),
                                  sensorValueInterface, "Value"),
              78.0);
    EXPECT_EQ(getProperty<bool>(temperaturePath(*exitSensor), critIface,
                                "CriticalAlarmHigh"),
              true);

    // With a slow filter the new raw value (54.08) is only blended in.
    exitSensor->alphaS = 0.3;
    exitSensor->alphaF = 0.3;
    emitValue(ps1Path, {{"Value", 300.0}});
    runFor(1200ms);
    exitSensor->updateReading();
    EXPECT_GT(exitSensor->value, 54.0);
    EXPECT_LT(exitSensor->value, 78.0);
}

TEST_F(ExitAirTest, UpdateReading_CfmOutsideQRange_UsesBoundaryFactors)
{
    struct Case
    {
        double qMin;
        double qMax;
        double expected;
    };
    std::shared_ptr<ExitAirTempSensor> noParent;
    auto cfm = startCfm("CFM Bounds", noParent);

    // CFM <= QMin uses PowerFactorMin (1): 25 + 1.76*300*1.14/37.5 = 41.05.
    // CFM >= QMax uses PowerFactorMax (2): 25 + 1.76*600*1.14/37.5 = 57.10.
    for (const Case& c : {Case{40.0, 80.0, 41.0}, Case{10.0, 30.0, 57.0}})
    {
        auto exitSensor = makeExit("Exit Air Bounds");
        exitSensor->qMin = c.qMin;
        exitSensor->qMax = c.qMax;
        exitSensor->setupMatches();
        EXPECT_TRUE(pollExit(*exitSensor, c.expected)) << "QMin " << c.qMin;
    }
}

TEST_F(ExitAirTest, UpdateReading_PowerOffsetOnly_UsesOffset)
{
    powerTreeEnabled = false;
    std::shared_ptr<ExitAirTempSensor> noParent;
    auto cfm = startCfm("CFM Offset", noParent);
    auto exitSensor = makeExit("Exit Air Offset");
    exitSensor->pOffset = 100.0;
    exitSensor->setupMatches();

    // 25 + 1.76 * 100 W * 1.14 / 37.5 = 30.35
    EXPECT_TRUE(pollExit(*exitSensor, 30.0));
}

TEST_F(ExitAirTest, UpdateReading_NoCfmSensors_NaNUntilCfmAdded)
{
    std::shared_ptr<ExitAirTempSensor> noParent;
    auto cfm = startCfm("CFM Late", noParent, false);
    auto exitSensor = makeExit("Exit Air No CFM");
    const int before = inletGets;
    exitSensor->setupMatches();
    waitForExitInputs(before);

    exitSensor->updateReading();
    EXPECT_TRUE(std::isnan(exitSensor->value));

    cfmSensors.push_back(cfm);
    EXPECT_TRUE(pollExit(*exitSensor, 49.0));
}

TEST_F(ExitAirTest, UpdateReading_CfmBelowHalfQMin_NaNUntilQMinLowered)
{
    std::shared_ptr<ExitAirTempSensor> noParent;
    auto cfm = startCfm("CFM Low", noParent);
    auto exitSensor = makeExit("Exit Air Low CFM");
    exitSensor->qMin = 100.0;
    const int before = inletGets;
    exitSensor->setupMatches();
    waitForExitInputs(before);

    // More failures than the error print budget.
    for (int i = 0; i < 7; ++i)
    {
        exitSensor->updateReading();
        EXPECT_TRUE(std::isnan(exitSensor->value));
    }

    exitSensor->qMin = 25.0;
    EXPECT_TRUE(pollExit(*exitSensor, 49.0));
}

TEST_F(ExitAirTest, UpdateReading_InletNaN_NaNUntilInletSignal)
{
    inletValue = std::numeric_limits<double>::quiet_NaN();
    std::shared_ptr<ExitAirTempSensor> noParent;
    auto cfm = startCfm("CFM Inlet NaN", noParent);
    auto exitSensor = makeExit("Exit Air Inlet NaN");
    const int before = inletGets;
    exitSensor->setupMatches();
    waitForExitInputs(before);

    for (int i = 0; i < 7; ++i)
    {
        exitSensor->updateReading();
        EXPECT_TRUE(std::isnan(exitSensor->value));
    }

    emitValue(inletPath, {{"Value", inletDefault}});
    EXPECT_TRUE(pollExit(*exitSensor, 49.0));
}

TEST_F(ExitAirTest, UpdateReading_InletGetFails_NaNUntilInletSignal)
{
    inletFails = true;
    std::shared_ptr<ExitAirTempSensor> noParent;
    auto cfm = startCfm("CFM Inlet Err", noParent);
    auto exitSensor = makeExit("Exit Air Inlet Err");
    const int before = inletGets;
    exitSensor->setupMatches();
    waitForExitInputs(before);

    exitSensor->updateReading();
    EXPECT_TRUE(std::isnan(exitSensor->value));

    emitValue(inletPath, {{"Value", inletDefault}});
    EXPECT_TRUE(pollExit(*exitSensor, 49.0));
}

TEST_F(ExitAirTest, UpdateReading_NoPowerReadings_NaNUntilPowerSignal)
{
    powerTreeEnabled = false;
    std::shared_ptr<ExitAirTempSensor> noParent;
    auto cfm = startCfm("CFM No Power", noParent);
    auto exitSensor = makeExit("Exit Air No Power");
    const int before = inletGets;
    exitSensor->setupMatches();
    waitForExitInputs(before);

    for (int i = 0; i < 7; ++i)
    {
        exitSensor->updateReading();
        EXPECT_TRUE(std::isnan(exitSensor->value));
    }

    // 25 + 1.76 * (600 W * 1.5) * 1.14 / 37.5 = 73.15
    emitValue(ps1Path, {{"Value", 600.0}});
    EXPECT_TRUE(pollExit(*exitSensor, 73.0));
}

TEST_F(ExitAirTest, ExitSetupMatches_SensorDestroyedEarly_RepliesIgnored)
{
    auto exitSensor = makeExit("Exit Air Weak");
    const int before = inletGets;
    exitSensor->setupMatches();
    exitSensor.reset();
    // Inlet and mapper replies arrive for an expired sensor.
    EXPECT_TRUE(runUntil([before] { return inletGets > before; }));
    runFor(200ms);

    // The PSU Get handler destroys this one between mapper and PSU replies.
    victimExit = makeExit("Exit Air Victim");
    victimExit->setupMatches();
    EXPECT_TRUE(runUntil([] { return !victimExit; }));
    runFor(200ms);
}

TEST_F(ExitAirTest, UpdateReading_PowerOff_ReportsUnavailable)
{
    auto exitSensor = makeExit("Exit Air Power");
    auto cfm = startCfm("CFM Power", exitSensor);
    exitSensor->setupMatches();
    ASSERT_TRUE(pollExit(*exitSensor, 49.0));

    hostIface->set_property(power::property, std::string(hostOff));
    ASSERT_TRUE(runUntil([] { return !isPowerOn(); }));

    exitSensor->updateReading();
    EXPECT_TRUE(std::isnan(exitSensor->value));
    EXPECT_EQ(getProperty<bool>(temperaturePath(*exitSensor),
                                availableInterfaceName, "Available"),
              false);
    cfm->updateReading();
    EXPECT_TRUE(std::isnan(cfm->value));

    // Power-on is applied after the 10 s delay in Utils.cpp.
    hostIface->set_property(power::property, std::string(hostRunning));
    EXPECT_TRUE(runUntil([] { return isPowerOn(); }, 12s));
}

// ---------------------------------------------------------------------------
// createSensor() with fake entity-manager configuration
// ---------------------------------------------------------------------------

TEST_F(ExitAirTest, CreateSensor_NoConnection_NothingCreated)
{
    std::shared_ptr<sdbusplus::asio::connection> noConn;
    createSensor(*testServer, createdExit, noConn);
    runFor(100ms);
    EXPECT_FALSE(createdExit);
    EXPECT_TRUE(cfmSensors.empty());
}

TEST_F(ExitAirTest, CreateSensor_ExitAndCfmConfig_SensorsCreatedAndLinked)
{
    // Paths sort so that the exit air sensor exists before the CFM sensor
    // that names it as parent.
    const std::string exitCfg =
        "/xyz/openbmc_project/inventory/system/board/Test_Board/A_Exit";
    const std::string cfmCfg =
        "/xyz/openbmc_project/inventory/system/board/Test_Board/B_Cfm";
    const std::string exitIface = configInterfaceName(exitAirType);
    const std::string cfmIface = configInterfaceName(cfmType);
    const std::string me = owner();
    configTree = {{exitCfg, {{me, {exitIface, exitIface + ".Thresholds0"}}}},
                  {cfmCfg, {{me, {cfmIface}}}}};

    auto exitCfgIface = addTestIface(
        exitCfg, exitIface, [](sdbusplus::asio::dbus_interface& iface) {
            iface.register_property("Name", std::string("Exit Air Cfg"));
            iface.register_property("PowerFactorMin", 1.0);
            iface.register_property("PowerFactorMax", 2.0);
            iface.register_property("QMin", 25.0);
            iface.register_property("QMax", 50.0);
            iface.register_property("AlphaS", 10.0);
            iface.register_property("AlphaF", 10.0);
            iface.register_property("SensorNumber", uint64_t{7});
            iface.register_property("LUN", uint64_t{1});
        });
    addTestIface(exitCfg, exitIface + ".Thresholds0",
                 [](sdbusplus::asio::dbus_interface& iface) {
                     iface.register_property("Severity", 1.0);
                     iface.register_property("Direction",
                                             std::string("greater than"));
                     iface.register_property("Value", 45.0);
                 });
    addTestIface(cfmCfg, cfmIface, [](sdbusplus::asio::dbus_interface& iface) {
        iface.register_property("Name", std::string("System Airflow"));
        iface.register_property("Tachs", std::vector<std::string>{"Fan 1"});
        iface.register_property("MaxCFM", 100.0);
        iface.register_property("C1", 50.0);
        iface.register_property("C2", 100.0);
        iface.register_property("TachMinPercent", 20.0);
        iface.register_property("TachMaxPercent", 80.0);
        iface.register_property("SensorNumber", uint64_t{8});
        iface.register_property("LUN", uint64_t{2});
    });

    createSensor(*testServer, createdExit, testConn);
    ASSERT_TRUE(runUntil([] { return createdExit && cfmSensors.size() == 1; }));

    EXPECT_EQ(createdExit->name, "Exit_Air_Cfg");
    EXPECT_EQ(createdExit->configurationPath, exitCfg);
    EXPECT_EQ(createdExit->sensorNumber, uint16_t{7});
    EXPECT_EQ(createdExit->lun, uint8_t{1});
    EXPECT_DOUBLE_EQ(createdExit->powerFactorMin, 1.0);
    EXPECT_DOUBLE_EQ(createdExit->powerFactorMax, 2.0);
    EXPECT_DOUBLE_EQ(createdExit->qMin, 25.0);
    EXPECT_DOUBLE_EQ(createdExit->qMax, 50.0);
    EXPECT_DOUBLE_EQ(createdExit->alphaS, 10.0);
    EXPECT_DOUBLE_EQ(createdExit->alphaF, 10.0);
    ASSERT_FALSE(createdExit->thresholds.empty());
    EXPECT_EQ(createdExit->thresholds[0].level, Level::CRITICAL);
    EXPECT_EQ(createdExit->thresholds[0].direction, Direction::HIGH);
    EXPECT_DOUBLE_EQ(createdExit->thresholds[0].value, 45.0);

    const auto& cfm = cfmSensors[0];
    EXPECT_EQ(cfm->name, "System_Airflow");
    EXPECT_EQ(cfm->tachs, std::vector<std::string>{"Fan_1"});
    EXPECT_DOUBLE_EQ(cfm->maxCFM, 100.0);
    EXPECT_DOUBLE_EQ(cfm->c1, 0.5);
    EXPECT_DOUBLE_EQ(cfm->c2, 1.0);
    EXPECT_DOUBLE_EQ(cfm->tachMinPercent, 20.0);
    EXPECT_DOUBLE_EQ(cfm->tachMaxPercent, 80.0);
    EXPECT_EQ(cfm->sensorNumber, uint16_t{8});
    EXPECT_EQ(cfm->lun, uint8_t{2});
    EXPECT_EQ(cfm->parent, createdExit);
    EXPECT_EQ(getProperty<double>(maxCfmPath, cfmSettingIface, "Limit"), 100.0);

    // The CFM change propagates to the exit air sensor.
    emitValue(fan1Path, {{"Value", 5000.0}});
    ASSERT_TRUE(pollExit(*createdExit, 49.0));
    EXPECT_EQ(getProperty<bool>(temperaturePath(*createdExit),
                                thresholds::getInterface(Level::CRITICAL),
                                "CriticalAlarmHigh"),
              true);

    // A configuration change rebuilds both sensors.
    exitCfgIface->set_property("Name", std::string("Exit Air Cfg 2"));
    createSensor(*testServer, createdExit, testConn);
    EXPECT_TRUE(runUntil([] {
        return createdExit && createdExit->name == "Exit_Air_Cfg_2" &&
               cfmSensors.size() == 1;
    }));
    EXPECT_EQ(cfmSensors[0]->parent, createdExit);
}

TEST_F(ExitAirTest, CreateSensor_CfmConfigWithoutIds_DefaultsUsed)
{
    const std::string cfmCfg =
        "/xyz/openbmc_project/inventory/system/board/Test_Board/Only_Cfm";
    const std::string cfmIface = configInterfaceName(cfmType);
    configTree = {{cfmCfg, {{owner(), {cfmIface}}}}};
    addTestIface(cfmCfg, cfmIface, [](sdbusplus::asio::dbus_interface& iface) {
        iface.register_property("Name", std::string("Lone Airflow"));
        iface.register_property("Tachs", std::vector<std::string>{"Fan 1"});
        iface.register_property("MaxCFM", 100.0);
        iface.register_property("C1", 50.0);
        iface.register_property("C2", 100.0);
        iface.register_property("TachMinPercent", 20.0);
        iface.register_property("TachMaxPercent", 80.0);
    });

    createSensor(*testServer, createdExit, testConn);
    ASSERT_TRUE(runUntil([] { return cfmSensors.size() == 1; }));

    EXPECT_FALSE(createdExit);
    EXPECT_EQ(cfmSensors[0]->name, "Lone_Airflow");
    EXPECT_EQ(cfmSensors[0]->sensorNumber, uint16_t{0});
    EXPECT_EQ(cfmSensors[0]->lun, uint8_t{0});
    EXPECT_FALSE(cfmSensors[0]->parent);
}

} // namespace
