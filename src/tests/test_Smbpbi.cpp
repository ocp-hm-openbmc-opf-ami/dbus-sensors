#include "CrashTrace.hpp"
#include "FakeConfig.hpp"
#include "ForkMain.hpp"
#include "SensorPaths.hpp"
#include "SysfsRedirect.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"

#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <boost/asio/error.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/random_access_file.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/container/flat_map.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus/match.hpp>
#include <sdbusplus/message.hpp>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

// The production main() is renamed so it does not clash with gtest_main; it
// is never called because it creates its own io_context and system bus
// connection and blocks in io.run().
#define main smbpbiMain
#include "../smbpbi/SmbpbiSensor.cpp"
#undef main

INSTALL_CRASH_TRACE()

namespace
{

using namespace std::chrono_literals;
using sysfs_redirect::FakeSysfs;
using thresholds::Direction;
using thresholds::Level;
using thresholds::Threshold;
using Bytes = std::array<uint8_t, 8>;

constexpr const char* configRoot =
    "/xyz/openbmc_project/inventory/system/board/";

// The sensors poll at one second granularity.
constexpr auto pollWait = 4s;

bool near(double a, double b)
{
    return std::fabs(a - b) < 1e-6;
}

Bytes bytesOf(uint64_t value)
{
    Bytes out{};
    for (size_t i = 0; i < out.size(); ++i)
    {
        out[i] = static_cast<uint8_t>(value >> (8 * i));
    }
    return out;
}

Bytes bytesOfDouble(double value)
{
    uint64_t raw = 0;
    std::memcpy(&raw, &value, sizeof(raw));
    return bytesOf(raw);
}

// Fake virtual EEPROM: answers I2C_FUNCS and the combined write-offset /
// read transaction with per-address data.
struct FakeEeprom
{
    std::map<uint8_t, Bytes> data;
    bool failFuncs = false;
    bool failTransfer = false;
    unsigned int lastOffsetLen = 0;
    unsigned int lastOffset = 0;

    void install()
    {
        sysfs_redirect::setI2cIoctlHandler(
            [this](unsigned long request, void* arg) {
                return handle(request, arg);
            });
    }

    int handle(unsigned long request, void* arg)
    {
        if (request == I2C_FUNCS)
        {
            if (failFuncs)
            {
                errno = EIO;
                return -1;
            }
            *static_cast<unsigned long*>(arg) = 0;
            return 0;
        }
        if (request == I2C_RDWR)
        {
            if (failTransfer)
            {
                errno = EIO;
                return -1;
            }
            auto* args = static_cast<i2c_rdwr_ioctl_data*>(arg);
            const i2c_msg& wr = args->msgs[0];
            const i2c_msg& rd = args->msgs[1];
            lastOffsetLen = wr.len;
            lastOffset =
                wr.len == 2
                    ? static_cast<unsigned int>(wr.buf[0] << 8 | wr.buf[1])
                    : wr.buf[0];
            auto found = data.find(static_cast<uint8_t>(rd.addr));
            Bytes bytes{};
            if (found != data.end())
            {
                bytes = found->second;
            }
            std::memcpy(rd.buf, bytes.data(),
                        std::min<size_t>(rd.len, bytes.size()));
            return 0;
        }
        errno = ENOTTY;
        return -1;
    }
};

// ---------------------------------------------------------------------------
// Pure helpers
// ---------------------------------------------------------------------------

TEST(SmbpbiHelperTest, CheckInvalidReading_AllFf_Invalid)
{
    std::array<uint8_t, 4> allFf{0xff, 0xff, 0xff, 0xff};
    std::array<uint8_t, 4> mixed{0xff, 0xff, 0xfe, 0xff};
    EXPECT_TRUE(checkInvalidReading(allFf.data(), allFf.size()));
    EXPECT_FALSE(checkInvalidReading(mixed.data(), mixed.size()));
    EXPECT_TRUE(checkInvalidReading(allFf.data(), 0));
}

// ---------------------------------------------------------------------------
// Must run before the fake EntityManager is claimed by any fixture.
// ---------------------------------------------------------------------------

TEST(SmbpbiCreateSensorsTest, EntityManagerAbsentOrNoConnection_NothingCreated)
{
    auto conn = test_bus::sharedConnection();
    if (!conn)
    {
        GTEST_SKIP() << "D-Bus session bus not available";
    }
    auto& io = test_bus::sharedIo();
    sdbusplus::asio::object_server server(conn, true);
    boost::container::flat_map<std::string, std::unique_ptr<SmbpbiSensor>>
        localSensors;
    std::shared_ptr<sdbusplus::asio::connection> none;

    createSensors(io, server, localSensors, none);
    createSensors(io, server, localSensors, conn);
    test_bus::runFor(io, 300ms);

    EXPECT_TRUE(localSensors.empty());
}

class SmbpbiTest : public testing::Test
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
        server->add_manager("/xyz/openbmc_project/inventory");
        objects = std::make_unique<fake_config::Objects>(*server);
        fake = std::make_unique<FakeSysfs>();
        eeprom = std::make_unique<FakeEeprom>();
        eeprom->install();
        sensors.clear();
    }

    void TearDown() override
    {
        if (!conn)
        {
            return;
        }
        sensors.clear();
        test_bus::runFor(io, 50ms);
        objects.reset();
        fake.reset();
    }

    std::unique_ptr<SmbpbiSensor> makeSensor(
        const std::string& name, std::string units, std::string valueType,
        uint8_t addr, uint16_t offset = 0x10, int bus = 5,
        std::vector<Threshold>&& thresholds = {})
    {
        std::string path = "/dev/i2c-" + std::to_string(bus);
        return std::make_unique<SmbpbiSensor>(
            conn, io, name, "/xyz/openbmc_project/inventory/system/board/E",
            objectType, *server, std::move(thresholds),
            static_cast<uint8_t>(bus), addr, offset, units, valueType, 1,
            -1000.0, 100000.0, path, PowerState::always);
    }

    void addDevice(int bus)
    {
        fake->writeFile("/dev/i2c-" + std::to_string(bus), "");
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
    std::unique_ptr<FakeEeprom> eeprom;
};

// The daemon's main(), run in a forked child (see ForkMain.hpp) so its
// start-up code and signal/timer handlers are exercised.
TEST_F(SmbpbiTest, Main_RunsInChild_StartsAndStops)
{
    fork_main::run(test_bus::sharedIo(), smbpbiMain,
                   std::chrono::milliseconds(6500),
                   [] { fork_main::pokeConfig(objectType); });
    SUCCEED();
}

TEST_F(SmbpbiTest, Read_AllValueTypes_ConvertedPerSensorType)
{
    addDevice(5);
    // Temperature: 25.5 and a negative -25.5 (SMBPBI fixed point).
    eeprom->data[0x10] = Bytes{0x80, 0x19, 0, 0, 0, 0, 0, 0};
    eeprom->data[0x11] = Bytes{0x80, 0xE7, 0xFF, 0xFF, 0, 0, 0, 0};
    // Power in milliwatts, energy in millijoules, plain voltage counts.
    eeprom->data[0x12] = bytesOf(150000);
    eeprom->data[0x13] = bytesOf(5000);
    eeprom->data[0x14] = bytesOf(12);
    // IEEE doubles, and "no data yet" (all 0xff) for both formats.
    eeprom->data[0x15] = bytesOfDouble(3.5);
    eeprom->data[0x16] = bytesOf(0xFFFFFFFFFFFFFFFFULL);
    eeprom->data[0x17] = bytesOf(0xFFFFFFFFFFFFFFFFULL);

    auto tempA = makeSensor("Temp A", "DegreesC", "UINT64", 0x10);
    auto tempB = makeSensor("Temp B", "DegreesC", "UINT64", 0x11);
    auto power = makeSensor("Power", "Watts", "UINT64", 0x12);
    auto energy = makeSensor("Energy", "Joules", "UINT64", 0x13);
    auto volts = makeSensor("Volts", "Volts", "UINT64", 0x14);
    auto floating = makeSensor("Float", "Watts", "FLOAT64", 0x15);
    auto noDataRaw = makeSensor("NoDataRaw", "Watts", "UINT64", 0x16);
    auto noDataFloat = makeSensor("NoDataFloat", "Watts", "FLOAT64", 0x17);
    for (auto* s :
         {tempA.get(), tempB.get(), power.get(), energy.get(), volts.get(),
          floating.get(), noDataRaw.get(), noDataFloat.get()})
    {
        s->init();
    }

    ASSERT_TRUE(test_bus::runUntil(
        io,
        [&] {
            return near(tempA->value, 25.5) && near(tempB->value, -25.5) &&
                   near(power->value, 150.0) && near(energy->value, 5.0) &&
                   near(volts->value, 12.0) && near(floating->value, 3.5);
        },
        pollWait));
    EXPECT_EQ(tempA->name, "Temp_A");
    EXPECT_TRUE(std::isnan(noDataRaw->value));
    EXPECT_TRUE(std::isnan(noDataFloat->value));
    EXPECT_EQ(noDataRaw->errCount, 0U);
}

TEST_F(SmbpbiTest, Read_TwoByteOffset_SentBigEndian)
{
    addDevice(5);
    eeprom->data[0x20] = bytesOf(1000);
    auto sensor = makeSensor("Power", "Watts", "UINT64", 0x20, 0x1234);
    sensor->init();

    ASSERT_TRUE(test_bus::runUntil(
        io, [&] { return near(sensor->value, 1.0); }, pollWait));
    EXPECT_EQ(eeprom->lastOffsetLen, 2U);
    EXPECT_EQ(eeprom->lastOffset, 0x1234U);
}

TEST_F(SmbpbiTest, Read_TransferFailures_CountedAsErrors)
{
    addDevice(5);
    eeprom->data[0x20] = bytesOf(1000);
    auto sensor = makeSensor("Power", "Watts", "UINT64", 0x20);
    sensor->init();
    size_t expected = 0;
    auto waitError = [&] {
        ++expected;
        return test_bus::runUntil(
            io, [&] { return sensor->errCount >= expected; }, pollWait);
    };

    eeprom->failFuncs = true;
    EXPECT_TRUE(waitError());
    eeprom->failFuncs = false;

    eeprom->failTransfer = true;
    EXPECT_TRUE(waitError());
    eeprom->failTransfer = false;

    ASSERT_TRUE(test_bus::runUntil(
        io, [&] { return near(sensor->value, 1.0); }, pollWait));
}

TEST_F(SmbpbiTest, Read_UnknownValueType_StopsPolling)
{
    addDevice(5);
    auto sensor = makeSensor("Odd", "Watts", "OTHER", 0x20);
    sensor->init();
    test_bus::runFor(io, 1500ms);
    EXPECT_TRUE(std::isnan(sensor->value));
}

TEST_F(SmbpbiTest, Construct_UnknownUnits_LogsAndMissingDeviceThrows)
{
    addDevice(5);
    auto odd = makeSensor("Odd", "Furlongs", "UINT64", 0x20);
    EXPECT_EQ(odd->sensorType, "");

    // Opening a bus without a device node fails in the constructor.
    EXPECT_ANY_THROW(makeSensor("Missing", "Watts", "UINT64", 0x20, 0x10, 9));
}

TEST_F(SmbpbiTest, Read_ThresholdCrossed_ChecksThresholds)
{
    addDevice(5);
    eeprom->data[0x20] = bytesOf(150000);
    auto sensor =
        makeSensor("Power", "Watts", "UINT64", 0x20, 0x10, 5,
                   {Threshold(Level::CRITICAL, Direction::HIGH, 100.0, 1.0)});
    sensor->init();

    ASSERT_TRUE(test_bus::runUntil(
        io, [&] { return near(sensor->value, 150.0); }, pollWait));
}

TEST_F(SmbpbiTest, CreateSensors_EntityManagerConfiguration_CreatesSensors)
{
    addDevice(5);
    eeprom->data[0x20] = bytesOf(150000);
    SensorBaseConfigMap cfg{
        {"Name", std::string("Gpu Power")},
        {"Bus", uint64_t{5}},
        {"Address", uint64_t{0x20}},
        {"ReadOffset", uint64_t{0x10}},
        {"Units", std::string("Watts")},
        {"ValueType", std::string("UINT64")},
        {"PollRate", uint64_t{1}},
        {"MinValue", 0.0},
        {"MaxValue", 1000.0}};
    objects->add(configRoot + std::string("Gpu1"), configInterface, cfg);
    objects->add(configRoot + std::string("Gpu1"),
                 std::string(configInterface) + ".Thresholds0",
                 {{"Severity", 1.0},
                  {"Direction", std::string("greater than")},
                  {"Value", 500.0}});
    // An invalid value type is reported and the object skipped.
    auto bad = cfg;
    bad["Name"] = std::string("Bad");
    bad["ValueType"] = std::string("STRING");
    objects->add(configRoot + std::string("Gpu2"), configInterface, bad);
    objects->add(configRoot + std::string("Other"), "xyz.openbmc_project.Other",
                 {{"Name", std::string("x")}});

    createSensors(io, *server, sensors, conn);

    ASSERT_TRUE(test_bus::runUntil(io, [&] {
        return sensors.contains("Gpu Power") && sensors["Gpu Power"] != nullptr;
    }));
    ASSERT_TRUE(test_bus::runUntil(
        io, [&] { return near(sensors["Gpu Power"]->value, 150.0); },
        pollWait));
    EXPECT_FALSE(sensors.contains("Bad") && sensors["Bad"] != nullptr);
}

} // namespace
