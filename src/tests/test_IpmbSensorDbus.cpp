#include "ForkMain.hpp"
#include "SensorPaths.hpp"
#include "TestBus.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"
#include "ipmb/IpmbSDRSensor.hpp"
#include "ipmb/IpmbSensor.hpp"
#include "sensor.hpp"

#include <systemd/sd-bus.h>

#include <boost/asio/error.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/container/flat_map.hpp>
#include <boost/system/error_code.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus.hpp>
#include <sdbusplus/bus/match.hpp>
#include <sdbusplus/exception.hpp>
#include <sdbusplus/message.hpp>
#include <sdbusplus/message/native_types.hpp>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

// IpmbSensorMain.cpp has no header: pull its file-scope handlers (sdrHandler,
// reinitSensors) and globals (sensors, sdrsensor, initCmdTimer) into this TU.
// main() is renamed so gtest_main stays the entry point; it is never called.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#define main ipmbSensorMain
#include "../ipmb/IpmbSensorMain.cpp"
#undef main
#pragma GCC diagnostic pop

#include <gtest/gtest.h>

// Defined with external linkage in IpmbSDRSensor.cpp but not declared in a
// header.
bool validateStatus(boost::system::error_code ec,
                    const IpmbMethodType& response, int hostIndex);

namespace
{

using namespace std::chrono_literals;

constexpr const char* bridgeService = "xyz.openbmc_project.Ipmi.Channel.Ipmb";
constexpr const char* bridgePath = "/xyz/openbmc_project/Ipmi/Channel/Ipmb";
constexpr const char* bridgeInterface = "org.openbmc.Ipmb";
constexpr const char* boardPath =
    "/xyz/openbmc_project/inventory/system/board/IpmbBoard";
constexpr const char* valueInterface = "xyz.openbmc_project.Sensor.Value";
constexpr const char* criticalInterface =
    "xyz.openbmc_project.Sensor.Threshold.Critical";
constexpr const char* sdrConfigInterface =
    "xyz.openbmc_project.Configuration.IpmbDevice";

constexpr uint8_t testDeviceAddress = 0x2c;
constexpr uint8_t testSmbusIndex = 0x05;
constexpr uint8_t reserveLsb = 0x5a;
constexpr uint8_t reserveMsb = 0xa5;
constexpr size_t sdrChunkSize = 18;
constexpr size_t sdrRecordSize = 72;
constexpr size_t sdrNameOffset = 57;

struct IpmbRequest
{
    uint8_t address;
    uint8_t netfn;
    uint8_t lun;
    uint8_t cmd;
    std::vector<uint8_t> data;
};

using Responder =
    std::function<std::optional<IpmbMethodType>(const IpmbRequest&)>;

IpmbMethodType okReply(const IpmbRequest& req, std::vector<uint8_t> payload,
                       int status = 0)
{
    return {status, req.netfn, req.lun, req.cmd, 0, std::move(payload)};
}

Responder fixedReply(int status, std::vector<uint8_t> payload)
{
    return [status, payload = std::move(payload)](
               const IpmbRequest& req) -> std::optional<IpmbMethodType> {
        return okReply(req, payload, status);
    };
}

Responder dbusFailure()
{
    return [](const IpmbRequest&) -> std::optional<IpmbMethodType> {
        return std::nullopt;
    };
}

bool isInitRequest(const IpmbRequest& req)
{
    return req.cmd == ipmi::me_bridge::sendRawPmbus && req.data.size() == 14 &&
           req.data[3] == 0x14;
}

// sd-bus only lets a message be read once it is sealed; sealing a locally
// built signal lets the handlers parse it without a bus round trip.
void sealForReading(sdbusplus::message_t& msg)
{
    EXPECT_GE(sd_bus_message_seal(msg.get(), 1, 0), 0);
    EXPECT_GE(sd_bus_message_rewind(msg.get(), 1), 0);
}

// ---------------------------------------------------------------------------
// SDR record helpers
// ---------------------------------------------------------------------------

struct SdrSpec
{
    uint16_t nextId = 0xffff;
    uint8_t type = 1;
    uint8_t number = 0;
    uint8_t linear = 0;
    uint8_t m = 1;
    uint8_t mTol = 0;
    uint8_t b = 0;
    uint8_t bAcc = 0;
    uint8_t rbExp = 0;
    uint8_t upperCrit = 0;
    uint8_t lowerCrit = 0;
    uint8_t unit = 1;
    uint8_t capability = 0;
    uint8_t negHandle = 0;
    std::string name = "SNS0";
};

// Record body length 48: handleSDRData waits for 48 + 7 = 55 bytes, i.e. four
// 18-byte Get SDR chunks, and checkSDRData reads the 4-character name at
// 48 + (48 / 16) * 4 - (4 - 1) = 57.
std::vector<uint8_t> makeSdrRecord(const SdrSpec& spec)
{
    std::vector<uint8_t> rec(sdrRecordSize, 0);
    rec[sdr::sdrNxtRecLSB] = static_cast<uint8_t>(spec.nextId & 0xff);
    rec[sdr::sdrNxtRecMSB] = static_cast<uint8_t>(spec.nextId >> 8);
    rec[sdr::sdrType] = spec.type;
    rec[sdr::dataLengthByte] = 48;
    rec[sdr::sdrSensorNum] = spec.number;
    rec[sdrtype01::sensorCapability] = spec.capability;
    rec[sdrtype01::sdrNegHandle] = spec.negHandle;
    rec[sdrtype01::sdrUnitType] = spec.unit;
    rec[sdrtype01::sdrLinearByte] = spec.linear;
    rec[sdrtype01::mDataByte] = spec.m;
    rec[sdrtype01::mTolDataByte] = spec.mTol;
    rec[sdrtype01::bDataByte] = spec.b;
    rec[sdrtype01::bAcuDataByte] = spec.bAcc;
    rec[sdrtype01::rbExpDataByte] = spec.rbExp;
    rec[sdrtype01::upperCriticalThreshold] = spec.upperCrit;
    rec[sdrtype01::lowerCriticalThreshold] = spec.lowerCrit;
    // Upper bits are not part of the length and must be masked off.
    rec[sdrtype01::nameLengthByte] =
        static_cast<uint8_t>(0xc0 | (spec.name.size() & 0x1f));
    std::copy(spec.name.begin(), spec.name.end(),
              rec.begin() + static_cast<std::ptrdiff_t>(sdrNameOffset));
    return rec;
}

// Serves Get SDR Repository Info, Reserve SDR Repository and Get SDR the way
// an IPMB device would, splitting each record into 18-byte chunks.
Responder sdrResponder(std::map<uint16_t, std::vector<uint8_t>> records,
                       uint16_t recordCount)
{
    return [records = std::move(records), recordCount](
               const IpmbRequest& req) -> std::optional<IpmbMethodType> {
        switch (req.cmd)
        {
            case sdr::cmdStorageGetSdrInfo:
            {
                std::vector<uint8_t> info(14, 0);
                info[0] = 0x51;
                info[1] = static_cast<uint8_t>(recordCount & 0xff);
                info[2] = static_cast<uint8_t>(recordCount >> 8);
                return okReply(req, info);
            }
            case sdr::cmdStorageReserveSdr:
                return okReply(req, {reserveLsb, reserveMsb});
            case sdr::cmdStorageGetSdr:
            {
                if (req.data.size() != 6)
                {
                    return std::nullopt;
                }
                const auto id =
                    static_cast<uint16_t>(req.data[2] | (req.data[3] << 8));
                const size_t offset =
                    static_cast<size_t>(req.data[4] / sdr::perCountByte) *
                    sdrChunkSize;
                auto it = records.find(id);
                if (it == records.end() ||
                    offset + sdrChunkSize > it->second.size())
                {
                    return std::nullopt;
                }
                auto first = it->second.begin() +
                             static_cast<std::ptrdiff_t>(offset);
                return okReply(req,
                               std::vector<uint8_t>(
                                   first, first + static_cast<std::ptrdiff_t>(
                                                      sdrChunkSize)));
            }
            default:
                return std::nullopt;
        }
    };
}

enum class Failure
{
    dbusError,
    badStatus,
    shortData
};

Responder failAt(Responder base, uint8_t failCmd, Failure failure)
{
    return [base = std::move(base), failCmd,
            failure](const IpmbRequest& req) -> std::optional<IpmbMethodType> {
        auto reply = base(req);
        if (req.cmd != failCmd || !reply)
        {
            return reply;
        }
        switch (failure)
        {
            case Failure::dbusError:
                return std::nullopt;
            case Failure::badStatus:
                std::get<0>(*reply) = 0xc1;
                return reply;
            case Failure::shortData:
                std::get<5>(*reply).pop_back();
                return reply;
        }
        return reply;
    };
}

// ---------------------------------------------------------------------------
// Pure decoding (no D-Bus)
// ---------------------------------------------------------------------------

TEST(IpmbIsValid, ShortOrUnavailable_False)
{
    EXPECT_FALSE(ipmi::sensor::isValid({0x10, 0x00}));
    EXPECT_FALSE(ipmi::sensor::isValid({0x10, 0x20, 0x00}));
    EXPECT_TRUE(ipmi::sensor::isValid({0x10, 0xc0, 0x00}));
}

TEST(IpmbProcessReading, Byte0_ValidatesOnlyGetSensorReading)
{
    double resp = 0.0;
    EXPECT_FALSE(IpmbSensor::processReading(
        ReadingFormat::byte0, ipmi::sensor::getSensorReading, {0x10}, resp, 0));
    EXPECT_FALSE(IpmbSensor::processReading(
        ReadingFormat::byte0, ipmi::sensor::getSensorReading,
        {0x10, 0x20, 0x00}, resp, 0));
    EXPECT_TRUE(IpmbSensor::processReading(
        ReadingFormat::byte0, ipmi::sensor::getSensorReading,
        {0x10, 0x00, 0x00}, resp, 0));
    EXPECT_DOUBLE_EQ(resp, 16.0);
    // Other commands are not checked against the Get Sensor Reading format.
    EXPECT_TRUE(IpmbSensor::processReading(ReadingFormat::byte0, 0x31, {0x07},
                                           resp, 0));
    EXPECT_DOUBLE_EQ(resp, 7.0);
}

TEST(IpmbProcessReading, Byte3_ShortData_FalseOtherwiseFourthByte)
{
    double resp = 0.0;
    EXPECT_FALSE(IpmbSensor::processReading(ReadingFormat::byte3, 0, {1, 2, 3},
                                            resp, 0));
    EXPECT_FALSE(IpmbSensor::processReading(ReadingFormat::byte3, 0, {1, 2, 3},
                                            resp, 1));
    EXPECT_TRUE(IpmbSensor::processReading(ReadingFormat::byte3, 0,
                                           {1, 2, 3, 0x42}, resp, 0));
    EXPECT_DOUBLE_EQ(resp, 66.0);
}

TEST(IpmbProcessReading, SmProFormats_DecodeAndRejectMissing)
{
    double resp = 0.0;
    for (auto format : {ReadingFormat::nineBit, ReadingFormat::tenBit,
                        ReadingFormat::fifteenBit})
    {
        EXPECT_FALSE(IpmbSensor::processReading(format, 0, {0x01}, resp, 0));
        EXPECT_FALSE(
            IpmbSensor::processReading(format, 0, {0x01, 0x02, 0x03}, resp, 3));
        // 0xffff means "missing or not supported".
        EXPECT_FALSE(
            IpmbSensor::processReading(format, 0, {0xff, 0xff}, resp, 0));
    }

    EXPECT_TRUE(IpmbSensor::processReading(ReadingFormat::nineBit, 0,
                                           {0x9c, 0x01}, resp, 0));
    EXPECT_DOUBLE_EQ(resp, -100.0);

    // Only the low two bits of the second byte belong to a 10-bit value.
    EXPECT_TRUE(IpmbSensor::processReading(ReadingFormat::tenBit, 0,
                                           {0x34, 0xff}, resp, 0));
    EXPECT_DOUBLE_EQ(resp, 820.0);

    // 15-bit millivolts, reported in volts.
    EXPECT_TRUE(IpmbSensor::processReading(ReadingFormat::fifteenBit, 0,
                                           {0x10, 0xa7}, resp, 0));
    EXPECT_DOUBLE_EQ(resp, 10.0);
}

TEST(IpmbProcessReading, ElevenBitFormats_DecodeBytesThreeAndFour)
{
    double resp = 0.0;
    for (auto format : {ReadingFormat::elevenBit, ReadingFormat::elevenBitShift,
                        ReadingFormat::linearElevenBit})
    {
        EXPECT_FALSE(
            IpmbSensor::processReading(format, 0, {0, 0, 0, 0}, resp, 0));
        EXPECT_FALSE(
            IpmbSensor::processReading(format, 0, {0, 0, 0, 0}, resp, 2));
    }

    EXPECT_TRUE(IpmbSensor::processReading(ReadingFormat::elevenBit, 0,
                                           {0, 0, 0, 0x34, 0x12}, resp, 0));
    EXPECT_DOUBLE_EQ(resp, 4660.0);
    EXPECT_TRUE(IpmbSensor::processReading(ReadingFormat::elevenBit, 0,
                                           {0, 0, 0, 0xfe, 0xff}, resp, 0));
    EXPECT_DOUBLE_EQ(resp, -2.0);

    EXPECT_TRUE(IpmbSensor::processReading(ReadingFormat::elevenBitShift, 0,
                                           {0, 0, 0, 0x10, 0x01}, resp, 0));
    EXPECT_DOUBLE_EQ(resp, 34.0);

    // Sign bit 10 is extended to 16 bits.
    EXPECT_TRUE(IpmbSensor::processReading(ReadingFormat::linearElevenBit, 0,
                                           {0, 0, 0, 0xff, 0x07}, resp, 0));
    EXPECT_DOUBLE_EQ(resp, -1.0);
    EXPECT_TRUE(IpmbSensor::processReading(ReadingFormat::linearElevenBit, 0,
                                           {0, 0, 0, 0x10, 0x00}, resp, 0));
    EXPECT_DOUBLE_EQ(resp, 16.0);
}

TEST(IpmbProcessReading, UnknownFormat_Throws)
{
    double resp = 0.0;
    EXPECT_THROW(IpmbSensor::processReading(static_cast<ReadingFormat>(42), 0,
                                            {1, 2, 3, 4, 5}, resp, 0),
                 std::runtime_error);
}

// ---------------------------------------------------------------------------
// SDR parsing without D-Bus
// ---------------------------------------------------------------------------

TEST(IpmbSdrValidateStatus, ErrorOrNonZeroStatus_False)
{
    const IpmbMethodType good{0, 0, 0, 0, 0, {}};
    const IpmbMethodType bad{1, 0, 0, 0, 0, {}};
    EXPECT_TRUE(validateStatus({}, good, 1));
    EXPECT_FALSE(validateStatus(
        boost::system::errc::make_error_code(boost::system::errc::io_error),
        good, 1));
    EXPECT_FALSE(validateStatus({}, bad, 1));
}

TEST(IpmbSdrDevice, Constructor_ShiftsAddressAndDerivesHostIndex)
{
    std::shared_ptr<sdbusplus::asio::connection> noConn;
    IpmbSDRDevice dev(noConn, 3);
    EXPECT_EQ(dev.commandAddress, 12);
    EXPECT_EQ(dev.hostIndex, 4);
    EXPECT_EQ(dev.validRecordCount, 1);
    EXPECT_EQ(dev.iCnt, 0);
}

TEST(IpmbSdrDevice, CheckSDRData_ShortOrNonType01_Ignored)
{
    constexpr uint8_t bus = 6;
    sensorRecord.erase(bus);
    sensorValRecord.erase(bus);
    std::shared_ptr<sdbusplus::asio::connection> noConn;
    IpmbSDRDevice dev(noConn, bus);

    std::vector<uint8_t> shortBuf(10, 0);
    dev.checkSDRData(shortBuf, 55);

    SdrSpec compact;
    compact.type = 2;
    auto compactRec = makeSdrRecord(compact);
    dev.checkSDRData(compactRec, 55);
    EXPECT_FALSE(sensorRecord.contains(bus));

    SdrSpec full;
    full.number = 0x5e;
    full.name = "FAN1";
    auto fullRec = makeSdrRecord(full);
    dev.checkSDRData(fullRec, 55);
    ASSERT_EQ(sensorRecord[bus].size(), 1U);
    EXPECT_EQ(sensorRecord[bus][0].sensorReadName, "FAN1");
    EXPECT_EQ(sensorRecord[bus][0].sensorNumber, 0x5e);
    sensorRecord.erase(bus);
    sensorValRecord.erase(bus);
}

TEST(IpmbSdrDevice, CheckSDRType01Threshold_NonLinear_Ignored)
{
    constexpr int bus = 7;
    sensorRecord.erase(bus);
    SdrSpec spec;
    spec.linear = 1;
    auto rec = makeSdrRecord(spec);
    IpmbSDRDevice::checkSDRType01Threshold(rec, bus, "NLIN");
    EXPECT_FALSE(sensorRecord.contains(bus));
    EXPECT_FALSE(sensorValRecord.contains(bus));
}

// ---------------------------------------------------------------------------
// D-Bus backed tests: a fake IPMB bridge (and EntityManager when needed) is
// hosted on the shared private session bus connection.
// ---------------------------------------------------------------------------

class IpmbBusTest : public testing::Test
{
  protected:
    void SetUp() override
    {
        conn = test_bus::sharedConnection();
        if (!conn)
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        test_bus::requestName(*conn, bridgeService);
        // Like main(): no ObjectManager at "/", one for the sensor tree.
        server = std::make_unique<sdbusplus::asio::object_server>(conn, true);
        server->add_manager("/xyz/openbmc_project/sensors");

        // The bridge replies with one "(iyyyyay)" struct, which is what
        // async_method_call reads into IpmbMethodType.
        bridge = server->add_interface(bridgePath, bridgeInterface);
        bridge->register_method(
            "sendRequest",
            [this](uint8_t address, uint8_t netfn, uint8_t reqLun, uint8_t cmd,
                   std::vector<uint8_t> data) {
                return handleRequest(
                    IpmbRequest{address, netfn, reqLun, cmd, std::move(data)});
            });
        bridge->initialize();

        sensorRecord.clear();
        sensorValRecord.clear();
    }

    void TearDown() override
    {
        // Drop hooks first: they may capture locals of the finished test.
        responder = nullptr;
        onRequest = nullptr;
        ::sensors.clear();
        sdrsensor.clear();
        initCmdTimer.reset();
        if (conn)
        {
            test_bus::runFor(io, 50ms);
        }
        if (bridge)
        {
            server->remove_interface(bridge);
            bridge.reset();
        }
        server.reset();
        sensorRecord.clear();
        sensorValRecord.clear();
    }

    IpmbMethodType handleRequest(IpmbRequest req)
    {
        requests.push_back(std::move(req));
        const IpmbRequest& last = requests.back();
        if (onRequest)
        {
            onRequest(last);
        }
        if (responder)
        {
            auto reply = responder(last);
            if (!reply)
            {
                throw sdbusplus::exception::SdBusError(EIO, "injected");
            }
            return *reply;
        }
        return okReply(last, {});
    }

    std::shared_ptr<IpmbSensor> makeSensor(
        const std::string& sensorName,
        const std::string& typeName = "temperature",
        std::vector<thresholds::Threshold> thresholdData = {},
        float pollRate = 100.0F, const std::string& configPath = boardPath,
        uint16_t sensorNumber = 0, uint8_t sensorLun = 0)
    {
        std::string sensorTypeName = typeName;
        return std::make_shared<IpmbSensor>(
            conn, io, sensorName, configPath, *server, std::move(thresholdData),
            testDeviceAddress, testSmbusIndex, pollRate, sensorTypeName,
            sensorNumber, sensorLun);
    }

    static void configure(IpmbSensor& sensor, const std::string& sensorClass,
                          const std::string& typeName,
                          const SensorBaseConfigMap& cfg = {})
    {
        sensor.parseConfigValues(cfg);
        ASSERT_TRUE(sensor.sensorClassType(sensorClass));
        sensor.sensorSubType(typeName);
    }

    static std::string sensorPath(const std::string& typeName,
                                  const std::string& escapedName)
    {
        return "/xyz/openbmc_project/sensors/" + typeName + "/" + escapedName;
    }

    template <typename T>
    std::optional<T> getProperty(const std::string& path,
                                 const std::string& iface,
                                 const std::string& prop)
    {
        auto result = std::make_shared<std::optional<T>>();
        auto done = std::make_shared<bool>(false);
        conn->async_method_call(
            [result, done](const boost::system::error_code& ec,
                           const std::variant<T>& v) {
                if (!ec)
                {
                    *result = std::get<T>(v);
                }
                *done = true;
            },
            conn->get_unique_name(), path, "org.freedesktop.DBus.Properties",
            "Get", iface, prop);
        EXPECT_TRUE(test_bus::runUntil(io, [done] { return *done; }));
        return *result;
    }

    template <typename T>
    bool waitForProperty(const std::string& path, const std::string& iface,
                         const std::string& prop, const T& expected)
    {
        return test_bus::runUntil(io, [&] {
            return getProperty<T>(path, iface, prop) == expected;
        });
    }

    size_t countRequests(const std::function<bool(const IpmbRequest&)>& pred)
    {
        return static_cast<size_t>(std::ranges::count_if(
            requests, [&pred](const IpmbRequest& r) { return pred(r); }));
    }

    bool runUntil(const std::function<bool()>& pred,
                  std::chrono::milliseconds timeout = 5s)
    {
        return test_bus::runUntil(io, pred, timeout);
    }

    sdbusplus::message_t configChangedMessage(
        const std::map<std::string, BasicVariantType>& values)
    {
        auto msg = conn->new_signal(
            "/xyz/openbmc_project/inventory/system/board/IpmbSdr",
            properties::interface, "PropertiesChanged");
        msg.append(std::string(sdrConfigInterface), values,
                   std::vector<std::string>{});
        sealForReading(msg);
        return msg;
    }

    sdbusplus::message_t hostStateMessage(const std::string& prop,
                                          const std::string& state)
    {
        auto msg = conn->new_signal(power::path, properties::interface,
                                    "PropertiesChanged");
        std::map<std::string, std::variant<std::string>> values{{prop, state}};
        msg.append(std::string(power::interface), values,
                   std::vector<std::string>{});
        sealForReading(msg);
        return msg;
    }

    sdbusplus::message_t interfacesRemovedMessage(
        const std::string& path, const std::vector<std::string>& ifaces)
    {
        auto msg = conn->new_signal("/xyz/openbmc_project/inventory",
                                    "org.freedesktop.DBus.ObjectManager",
                                    "InterfacesRemoved");
        msg.append(sdbusplus::message::object_path(path), ifaces);
        sealForReading(msg);
        return msg;
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    std::unique_ptr<sdbusplus::asio::object_server> server;
    std::shared_ptr<sdbusplus::asio::dbus_interface> bridge;
    std::vector<IpmbRequest> requests;
    Responder responder;
    std::function<void(const IpmbRequest&)> onRequest;
};

// ---------------------------------------------------------------------------
// IpmbSensor construction and configuration
// ---------------------------------------------------------------------------

// The daemon's main(), run in a forked child (see ForkMain.hpp) so its
// start-up code and signal/timer handlers are exercised.
TEST_F(IpmbBusTest, Main_RunsInChild_StartsAndStops)
{
    fork_main::run(test_bus::sharedIo(), ipmbSensorMain,
                   std::chrono::milliseconds(6500),
                   [] { fork_main::pokeConfig(sensorType); });
    SUCCEED();
}

TEST_F(IpmbBusTest, Constructor_ThresholdsAndName_InterfacesCreated)
{
    auto sensor = makeSensor(
        "CPU 1 Temp", "temperature",
        {thresholds::Threshold(thresholds::Level::WARNING,
                               thresholds::Direction::HIGH, 80.0),
         thresholds::Threshold(thresholds::Level::CRITICAL,
                               thresholds::Direction::LOW, 5.0)},
        1.5F, boardPath, 12, 3);

    EXPECT_EQ(sensor->name, "CPU_1_Temp");
    EXPECT_EQ(sensor->configurationPath, boardPath);
    EXPECT_EQ(sensor->configInterface,
              "xyz.openbmc_project.Configuration.IpmbSensor");
    EXPECT_EQ(sensor->sensorPollMs, 1500);
    EXPECT_EQ(sensor->deviceAddress, testDeviceAddress);
    EXPECT_EQ(sensor->hostSMbusIndex, testSmbusIndex);
    EXPECT_EQ(sensor->sensorNumber, 12);
    EXPECT_EQ(sensor->lun, 3);
    EXPECT_EQ(sensor->readState, PowerState::on);
    EXPECT_DOUBLE_EQ(sensor->maxValue, 255.0);
    EXPECT_DOUBLE_EQ(sensor->minValue, 0.0);
    ASSERT_NE(sensor->sensorInterface, nullptr);
    EXPECT_EQ(sensor->sensorInterface->get_object_path(),
              sensorPath("temperature", "CPU_1_Temp"));
    EXPECT_NE(sensor->association, nullptr);
    EXPECT_NE(sensor->thresholdInterfaces[static_cast<size_t>(
                  thresholds::Level::WARNING)],
              nullptr);
    EXPECT_NE(sensor->thresholdInterfaces[static_cast<size_t>(
                  thresholds::Level::CRITICAL)],
              nullptr);
}

TEST_F(IpmbBusTest, GetSubTypeUnits_EachSubType_MatchingUnit)
{
    auto sensor = makeSensor("Units");
    const std::array<std::pair<IpmbSubType, const char*>, 5> expected{{
        {IpmbSubType::temp, sensor_paths::unitDegreesC},
        {IpmbSubType::curr, sensor_paths::unitAmperes},
        {IpmbSubType::power, sensor_paths::unitWatts},
        {IpmbSubType::volt, sensor_paths::unitVolts},
        {IpmbSubType::util, sensor_paths::unitPercent},
    }};
    for (const auto& [subType, unit] : expected)
    {
        sensor->subType = subType;
        EXPECT_EQ(sensor->getSubTypeUnits(), unit);
    }
    sensor->subType = IpmbSubType::none;
    EXPECT_THROW(sensor->getSubTypeUnits(), std::runtime_error);
}

TEST_F(IpmbBusTest, SensorClassType_KnownClasses_SetType)
{
    auto sensor = makeSensor("Classes");
    const std::array<std::pair<const char*, IpmbType>, 7> classes{{
        {"PxeBridgeTemp", IpmbType::PXE1410CVR},
        {"IRBridgeTemp", IpmbType::IR38363VR},
        {"HSCBridge", IpmbType::ADM1278HSC},
        {"MpsBridgeTemp", IpmbType::mpsVR},
        {"METemp", IpmbType::meSensor},
        {"MESensor", IpmbType::meSensor},
        {"SMPro", IpmbType::SMPro},
    }};
    for (const auto& [sensorClass, type] : classes)
    {
        sensor->type = IpmbType::none;
        EXPECT_TRUE(sensor->sensorClassType(sensorClass)) << sensorClass;
        EXPECT_EQ(sensor->type, type) << sensorClass;
    }

    sensor->type = IpmbType::none;
    EXPECT_FALSE(sensor->sensorClassType("Bogus"));
    EXPECT_EQ(sensor->type, IpmbType::none);
}

TEST_F(IpmbBusTest, SensorSubType_Names_MapToSubType)
{
    auto sensor = makeSensor("SubTypes");
    const std::array<std::pair<const char*, IpmbSubType>, 6> names{{
        {"voltage", IpmbSubType::volt},
        {"power", IpmbSubType::power},
        {"current", IpmbSubType::curr},
        {"utilization", IpmbSubType::util},
        {"temperature", IpmbSubType::temp},
        {"anything", IpmbSubType::temp},
    }};
    for (const auto& [typeName, subType] : names)
    {
        sensor->sensorSubType(typeName);
        EXPECT_EQ(sensor->subType, subType) << typeName;
    }
}

TEST_F(IpmbBusTest, ParseConfigValues_ScaleOffsetPowerState_Applied)
{
    auto sensor = makeSensor("Config");
    sensor->parseConfigValues({{"ScaleValue", 2.5},
                               {"OffsetValue", int64_t{-3}},
                               {"PowerState", std::string("BiosPost")}});
    EXPECT_DOUBLE_EQ(sensor->scaleVal, 2.5);
    EXPECT_DOUBLE_EQ(sensor->offsetVal, -3.0);
    EXPECT_EQ(sensor->readState, PowerState::biosPost);

    auto plain = makeSensor("Config Default");
    plain->parseConfigValues({});
    EXPECT_DOUBLE_EQ(plain->scaleVal, 1.0);
    EXPECT_DOUBLE_EQ(plain->offsetVal, 0.0);
    EXPECT_EQ(plain->readState, PowerState::always);
}

TEST_F(IpmbBusTest, LoadDefaults_MeSensor_GetSensorReading)
{
    auto sensor = makeSensor("ME");
    sensor->type = IpmbType::meSensor;
    sensor->subType = IpmbSubType::temp;
    sensor->loadDefaults();
    EXPECT_EQ(sensor->commandAddress, 1);
    EXPECT_EQ(sensor->netfn, ipmi::sensor::netFn);
    EXPECT_EQ(sensor->command, ipmi::sensor::getSensorReading);
    EXPECT_EQ(sensor->commandData, std::vector<uint8_t>{testDeviceAddress});
    EXPECT_EQ(sensor->readingFormat, ReadingFormat::byte0);
    EXPECT_FALSE(sensor->initCommand.has_value());
    EXPECT_DOUBLE_EQ(sensor->maxValue, 255.0);

    // Utilization is reported as a percentage.
    sensor->subType = IpmbSubType::util;
    sensor->loadDefaults();
    EXPECT_DOUBLE_EQ(sensor->maxValue, 100.0);
    EXPECT_DOUBLE_EQ(sensor->minValue, 0.0);
}

TEST_F(IpmbBusTest, LoadDefaults_PmbusBridges_RawPmbusCommands)
{
    const std::vector<uint8_t> readTemp{
        0x57, 0x01, 0x00, 0x16, testSmbusIndex, testDeviceAddress,
        0x00, 0x00, 0x00, 0x00, 0x01,           0x02,
        0x8d};
    const std::vector<uint8_t> pageZero{
        0x57, 0x01, 0x00, 0x14, testSmbusIndex, testDeviceAddress,
        0x00, 0x00, 0x00, 0x00, 0x02,           0x00,
        0x00, 0x00};

    auto sensor = makeSensor("Bridges");
    sensor->subType = IpmbSubType::temp;

    sensor->type = IpmbType::PXE1410CVR;
    sensor->loadDefaults();
    EXPECT_EQ(sensor->commandAddress, 1);
    EXPECT_EQ(sensor->netfn, ipmi::me_bridge::netFn);
    EXPECT_EQ(sensor->command, ipmi::me_bridge::sendRawPmbus);
    EXPECT_EQ(sensor->initCommand, ipmi::me_bridge::sendRawPmbus);
    EXPECT_EQ(sensor->commandData, readTemp);
    EXPECT_EQ(sensor->initData, pageZero);
    EXPECT_EQ(sensor->readingFormat, ReadingFormat::linearElevenBit);

    auto ir = makeSensor("IR");
    ir->type = IpmbType::IR38363VR;
    ir->subType = IpmbSubType::temp;
    ir->loadDefaults();
    EXPECT_EQ(ir->netfn, ipmi::me_bridge::netFn);
    EXPECT_EQ(ir->commandData, readTemp);
    EXPECT_FALSE(ir->initCommand.has_value());
    EXPECT_EQ(ir->readingFormat, ReadingFormat::elevenBitShift);

    auto mps = makeSensor("MPS");
    mps->type = IpmbType::mpsVR;
    mps->subType = IpmbSubType::temp;
    mps->loadDefaults();
    EXPECT_EQ(mps->commandData, readTemp);
    EXPECT_EQ(mps->initCommand, ipmi::me_bridge::sendRawPmbus);
    EXPECT_EQ(mps->initData, pageZero);
    EXPECT_EQ(mps->readingFormat, ReadingFormat::byte3);
}

TEST_F(IpmbBusTest, LoadDefaults_Adm1278_DependsOnSubType)
{
    auto sensor = makeSensor("HSC");
    sensor->type = IpmbType::ADM1278HSC;

    sensor->subType = IpmbSubType::temp;
    sensor->loadDefaults();
    EXPECT_EQ(sensor->commandAddress, 1);
    EXPECT_EQ(sensor->netfn, ipmi::me_bridge::netFn);
    EXPECT_EQ(sensor->command, ipmi::me_bridge::sendRawPmbus);
    EXPECT_EQ(sensor->commandData,
              (std::vector<uint8_t>{0x57, 0x01, 0x00, 0x86, testDeviceAddress,
                                    0x00, 0x00, 0x01, 0x02, 0x8d}));
    EXPECT_EQ(sensor->readingFormat, ReadingFormat::elevenBit);

    sensor->subType = IpmbSubType::curr;
    sensor->loadDefaults();
    EXPECT_EQ(sensor->commandData.back(), 0x8c);
    EXPECT_EQ(sensor->readingFormat, ReadingFormat::elevenBit);

    for (auto subType : {IpmbSubType::power, IpmbSubType::volt})
    {
        sensor->subType = subType;
        sensor->loadDefaults();
        EXPECT_EQ(sensor->netfn, ipmi::sensor::netFn);
        EXPECT_EQ(sensor->command, ipmi::sensor::getSensorReading);
        EXPECT_EQ(sensor->commandData, std::vector<uint8_t>{testDeviceAddress});
        EXPECT_EQ(sensor->readingFormat, ReadingFormat::byte0);
    }

    sensor->subType = IpmbSubType::util;
    EXPECT_THROW(sensor->loadDefaults(), std::runtime_error);
}

TEST_F(IpmbBusTest, LoadDefaults_SmPro_FormatPerSubType)
{
    auto sensor = makeSensor("SMPro");
    sensor->type = IpmbType::SMPro;
    const std::array<std::pair<IpmbSubType, ReadingFormat>, 4> formats{{
        {IpmbSubType::temp, ReadingFormat::nineBit},
        {IpmbSubType::power, ReadingFormat::tenBit},
        {IpmbSubType::curr, ReadingFormat::fifteenBit},
        {IpmbSubType::volt, ReadingFormat::fifteenBit},
    }};
    for (const auto& [subType, format] : formats)
    {
        sensor->subType = subType;
        sensor->loadDefaults();
        EXPECT_EQ(sensor->commandAddress, 0);
        EXPECT_EQ(sensor->netfn, 0x30);
        EXPECT_EQ(sensor->command, 0x31);
        EXPECT_EQ(sensor->commandData,
                  (std::vector<uint8_t>{0x9e, testDeviceAddress}));
        EXPECT_EQ(sensor->readingFormat, format);
    }

    sensor->subType = IpmbSubType::util;
    EXPECT_THROW(sensor->loadDefaults(), std::runtime_error);
}

TEST_F(IpmbBusTest, Init_UnknownType_Throws)
{
    auto sensor = makeSensor("Untyped");
    EXPECT_THROW(sensor->loadDefaults(), std::runtime_error);
    EXPECT_THROW(sensor->init(), std::runtime_error);
}

// ---------------------------------------------------------------------------
// Polling through the fake bridge
// ---------------------------------------------------------------------------

TEST_F(IpmbBusTest, Poll_MeSensor_PublishesScaledReadingAndAlarm)
{
    responder = fixedReply(0, {0x2a, 0x00, 0x00});
    auto sensor =
        makeSensor("ME Temp", "temperature",
                   {thresholds::Threshold(thresholds::Level::CRITICAL,
                                          thresholds::Direction::HIGH, 50.0)},
                   0.01F, boardPath, 7, 2);
    configure(*sensor, "METemp", "temperature",
              {{"ScaleValue", 2.0}, {"OffsetValue", 1.0}});
    sensor->init();

    const std::string path = sensorPath("temperature", "ME_Temp");
    EXPECT_TRUE(waitForProperty<double>(path, valueInterface, "Value", 85.0));
    EXPECT_DOUBLE_EQ(sensor->value, 85.0);
    // Raw bytes are kept little-endian for debug output.
    EXPECT_DOUBLE_EQ(sensor->rawValue, 42.0);
    EXPECT_EQ(getProperty<std::string>(path, valueInterface, "Unit"),
              sensor_paths::unitDegreesC);
    EXPECT_EQ(getProperty<uint16_t>(path, valueInterface, "SensorNumber"),
              uint16_t{7});
    EXPECT_EQ(getProperty<uint8_t>(path, valueInterface, "LUN"), uint8_t{2});
    EXPECT_TRUE(waitForProperty<bool>(path, criticalInterface,
                                      "CriticalAlarmHigh", true));

    ASSERT_FALSE(requests.empty());
    const IpmbRequest& req = requests.front();
    EXPECT_EQ(req.address, 1);
    EXPECT_EQ(req.netfn, ipmi::sensor::netFn);
    // The sensor's own LUN is used, not the file-level default.
    EXPECT_EQ(req.lun, 2);
    EXPECT_EQ(req.cmd, ipmi::sensor::getSensorReading);
    EXPECT_EQ(req.data, std::vector<uint8_t>{testDeviceAddress});
}

TEST_F(IpmbBusTest, Poll_ErrorReplies_MarkNonFunctionalThenRecover)
{
    enum class Mode
    {
        good,
        dbusError,
        badStatus,
        empty,
        unavailable
    };
    auto mode = std::make_shared<Mode>(Mode::good);
    responder =
        [mode](const IpmbRequest& req) -> std::optional<IpmbMethodType> {
        switch (*mode)
        {
            case Mode::dbusError:
                return std::nullopt;
            case Mode::badStatus:
                return okReply(req, {0x2a, 0x00, 0x00}, 0xc0);
            case Mode::empty:
                return okReply(req, {});
            case Mode::unavailable:
                return okReply(req, {0x2a, 0x20, 0x00});
            case Mode::good:
                break;
        }
        return okReply(req, {0x2a, 0x00, 0x00});
    };

    auto sensor = makeSensor("ME Errors", "temperature", {}, 0.01F);
    configure(*sensor, "MESensor", "temperature");
    sensor->init();
    const std::string path = sensorPath("temperature", "ME_Errors");
    ASSERT_TRUE(waitForProperty<double>(path, valueInterface, "Value", 42.0));

    for (Mode failure :
         {Mode::dbusError, Mode::badStatus, Mode::empty, Mode::unavailable})
    {
        SCOPED_TRACE(static_cast<int>(failure));
        *mode = failure;
        ASSERT_TRUE(runUntil([&sensor] { return sensor->inError(); }));
        EXPECT_TRUE(std::isnan(sensor->value));
        EXPECT_TRUE(waitForProperty<bool>(path, operationalInterfaceName,
                                          "Functional", false));

        *mode = Mode::good;
        ASSERT_TRUE(runUntil([&sensor] {
            return !sensor->inError() && sensor->value == 42.0;
        }));
        EXPECT_TRUE(waitForProperty<bool>(path, operationalInterfaceName,
                                          "Functional", true));
    }
}

TEST_F(IpmbBusTest, Poll_SmProPower_SendsOemCommandAndDecodesTenBit)
{
    responder = fixedReply(0, {0x64, 0xfc});
    auto sensor = makeSensor("SMPro Power", "power", {}, 0.01F);
    configure(*sensor, "SMPro", "power");
    sensor->init();

    const std::string path = sensorPath("power", "SMPro_Power");
    EXPECT_TRUE(waitForProperty<double>(path, valueInterface, "Value", 100.0));
    EXPECT_EQ(getProperty<std::string>(path, valueInterface, "Unit"),
              sensor_paths::unitWatts);
    ASSERT_FALSE(requests.empty());
    EXPECT_EQ(requests.front().address, 0);
    EXPECT_EQ(requests.front().netfn, 0x30);
    EXPECT_EQ(requests.front().cmd, 0x31);
    EXPECT_EQ(requests.front().data,
              (std::vector<uint8_t>{0x9e, testDeviceAddress}));
}

TEST_F(IpmbBusTest, Poll_HostOff_PublishesUnavailableWithoutRequest)
{
    auto sensor = makeSensor("Host Off Temp", "temperature", {}, 0.01F);
    // Keep the constructor's PowerState::on; nothing reports the host as on,
    // so readings are suppressed (setInitialProperties sets up the match).
    ASSERT_TRUE(sensor->sensorClassType("METemp"));
    sensor->sensorSubType("temperature");
    sensor->init();

    const std::string path = sensorPath("temperature", "Host_Off_Temp");
    EXPECT_TRUE(waitForProperty<bool>(path, availableInterfaceName, "Available",
                                      false));
    test_bus::runFor(io, 50ms);
    EXPECT_TRUE(std::isnan(sensor->value));
    EXPECT_TRUE(requests.empty());
}

TEST_F(IpmbBusTest, Poll_SensorDestroyedBeforeReply_ReplyIgnored)
{
    std::shared_ptr<IpmbSensor> sensor =
        makeSensor("Gone Temp", "temperature", {}, 0.01F);
    configure(*sensor, "METemp", "temperature");
    onRequest = [this, &sensor](const IpmbRequest&) {
        // Defer: destroy after the handler returns, before the reply is read.
        boost::asio::post(io, [&sensor] { sensor.reset(); });
    };
    sensor->init();

    ASSERT_TRUE(runUntil([&sensor] { return sensor == nullptr; }));
    test_bus::runFor(io, 100ms);
    EXPECT_EQ(requests.size(), 1U);
}

TEST_F(IpmbBusTest, Poll_SensorDestroyedWhileWaiting_TimerCancelled)
{
    auto sensor = makeSensor("Cancelled Temp", "temperature", {}, 0.05F);
    configure(*sensor, "METemp", "temperature");
    sensor->init();
    sensor.reset();
    test_bus::runFor(io, 150ms);
    EXPECT_TRUE(requests.empty());
}

// ---------------------------------------------------------------------------
// Init command
// ---------------------------------------------------------------------------

TEST_F(IpmbBusTest, RunInitCmd_PxeBridge_SendsPageZeroForEachReplyKind)
{
    auto sensor = makeSensor("PXE VR");
    sensor->type = IpmbType::PXE1410CVR;
    sensor->subType = IpmbSubType::temp;
    sensor->loadDefaults();

    const std::array<Responder, 3> replies{fixedReply(0, {}),
                                           fixedReply(0xc1, {}), dbusFailure()};
    size_t expected = 0;
    for (const auto& reply : replies)
    {
        responder = reply;
        sensor->runInitCmd();
        ++expected;
        ASSERT_TRUE(runUntil([this, expected] {
            return countRequests(isInitRequest) == expected;
        }));
        test_bus::runFor(io, 30ms);
    }

    const IpmbRequest& req = requests.back();
    EXPECT_EQ(req.address, 1);
    EXPECT_EQ(req.netfn, ipmi::me_bridge::netFn);
    EXPECT_EQ(req.lun, 0);
    EXPECT_EQ(req.cmd, ipmi::me_bridge::sendRawPmbus);
    EXPECT_EQ(req.data, sensor->initData);

    // Sensors without an init command send nothing.
    auto me = makeSensor("No Init");
    me->type = IpmbType::meSensor;
    me->subType = IpmbSubType::temp;
    me->loadDefaults();
    me->runInitCmd();
    test_bus::runFor(io, 100ms);
    EXPECT_EQ(requests.size(), replies.size());
}

TEST_F(IpmbBusTest, RunInitCmd_SensorDestroyedBeforeReply_ReplyIgnored)
{
    std::shared_ptr<IpmbSensor> sensor = makeSensor("Gone VR");
    configure(*sensor, "MpsBridgeTemp", "temperature");
    onRequest = [this, &sensor](const IpmbRequest& req) {
        if (isInitRequest(req))
        {
            boost::asio::post(io, [&sensor] { sensor.reset(); });
        }
    };
    sensor->init();

    ASSERT_TRUE(runUntil([&sensor] { return sensor == nullptr; }));
    test_bus::runFor(io, 100ms);
    EXPECT_EQ(countRequests(isInitRequest), 1U);
}

// ---------------------------------------------------------------------------
// createSensors / interfaceRemoved
// ---------------------------------------------------------------------------

TEST_F(IpmbBusTest, CreateSensors_NullConnection_NoOp)
{
    boost::container::flat_map<std::string, std::shared_ptr<IpmbSensor>>
        created;
    std::shared_ptr<sdbusplus::asio::connection> noConn;
    createSensors(io, *server, created, noConn);
    test_bus::runFor(io, 50ms);
    EXPECT_TRUE(created.empty());
}

TEST_F(IpmbBusTest, CreateSensors_NoEntityManagerObjects_NoSensors)
{
    // Either the name is unowned or (after the fake EM test) nothing serves
    // ObjectManager at the inventory path: both are D-Bus errors.
    boost::container::flat_map<std::string, std::shared_ptr<IpmbSensor>>
        created;
    createSensors(io, *server, created, conn);
    test_bus::runFor(io, 300ms);
    EXPECT_TRUE(created.empty());
}

TEST_F(IpmbBusTest, CreateSensors_FakeEntityManager_BuildsConfiguredSensors)
{
    test_bus::requestName(*conn, entityManagerName);
    sdbusplus::asio::object_server emServer(conn, true);
    emServer.add_manager("/xyz/openbmc_project/inventory");

    auto addConfig = [&emServer](const std::string& path,
                                 const std::string& iface,
                                 const SensorBaseConfigMap& props) {
        auto intf = emServer.add_interface(path, iface);
        for (const auto& [key, value] : props)
        {
            std::visit([&intf, &key](
                           const auto& v) { intf->register_property(key, v); },
                       value);
        }
        intf->initialize();
        return intf;
    };

    const std::string cfgA = "/xyz/openbmc_project/inventory/system/board/EmA";
    const std::string cfgB = "/xyz/openbmc_project/inventory/system/board/EmB";
    const std::string cfgC = "/xyz/openbmc_project/inventory/system/board/EmC";
    const std::string cfgD = "/xyz/openbmc_project/inventory/system/board/EmD";
    const std::string base = "xyz.openbmc_project.Configuration.IpmbSensor";

    std::vector<std::shared_ptr<sdbusplus::asio::dbus_interface>> ifaces{
        addConfig(cfgA, base,
                  {{"Name", std::string("Em A Temp")},
                   {"Address", uint64_t{0x20}},
                   {"Class", std::string("METemp")},
                   {"HostSMbusIndex", uint64_t{4}},
                   {"PollRate", 0.05},
                   {"Bus", uint64_t{1}},
                   {"SensorType", std::string("temperature")},
                   {"SensorNumber", uint64_t{9}},
                   {"LUN", uint64_t{1}},
                   {"ScaleValue", 1.0},
                   {"OffsetValue", 0.0},
                   {"PowerState", std::string("Always")}}),
        addConfig(cfgA, base + ".Thresholds0",
                  {{"Direction", std::string("greater than")},
                   {"Name", std::string("upper critical")},
                   {"Severity", 1.0},
                   {"Value", 90.0}}),
        addConfig(cfgB, base,
                  {{"Name", std::string("Em B Power")},
                   {"Address", uint64_t{0x30}},
                   {"Class", std::string("HSCBridge")},
                   {"SensorType", std::string("power")}}),
        // Missing Severity: thresholds fail to parse, sensor still created.
        addConfig(cfgB, base + ".Thresholds0",
                  {{"Direction", std::string("less than")}, {"Value", 1.0}}),
        addConfig(cfgC, base,
                  {{"Name", std::string("Em C Bad")},
                   {"Address", uint64_t{0x01}},
                   {"Class", std::string("Bogus")}}),
        addConfig(cfgD, "xyz.openbmc_project.Configuration.Other",
                  {{"Name", std::string("Unrelated")}}),
    };

    responder = [](const IpmbRequest& req) -> std::optional<IpmbMethodType> {
        const uint8_t reading = req.data.empty() ? 0 : req.data[0];
        return okReply(req, {static_cast<uint8_t>(reading + 1), 0x00, 0x00});
    };

    boost::container::flat_map<std::string, std::shared_ptr<IpmbSensor>>
        created;
    createSensors(io, *server, created, conn);
    ASSERT_TRUE(runUntil([&created] { return created.size() == 3; }));

    IpmbSensor* a = created.at("Em A Temp").get();
    ASSERT_NE(a, nullptr);
    EXPECT_EQ(a->type, IpmbType::meSensor);
    EXPECT_EQ(a->subType, IpmbSubType::temp);
    EXPECT_EQ(a->deviceAddress, 0x20);
    EXPECT_EQ(a->hostSMbusIndex, 4);
    EXPECT_EQ(a->sensorPollMs, 50);
    EXPECT_EQ(a->sensorNumber, 9);
    EXPECT_EQ(a->lun, 1);
    EXPECT_EQ(a->readState, PowerState::always);
    EXPECT_EQ(a->configurationPath, cfgA);
    EXPECT_TRUE(
        std::ranges::any_of(a->thresholds, [](const thresholds::Threshold& t) {
            return t.level == thresholds::Level::CRITICAL &&
                   t.direction == thresholds::Direction::HIGH &&
                   t.value == 90.0;
        }));
    const std::string pathA = sensorPath("temperature", "Em_A_Temp");
    EXPECT_TRUE(waitForProperty<double>(pathA, valueInterface, "Value", 33.0));
    EXPECT_EQ(getProperty<double>(pathA, criticalInterface, "CriticalHigh"),
              90.0);

    IpmbSensor* b = created.at("Em B Power").get();
    ASSERT_NE(b, nullptr);
    EXPECT_EQ(b->type, IpmbType::ADM1278HSC);
    EXPECT_EQ(b->subType, IpmbSubType::power);
    EXPECT_EQ(b->hostSMbusIndex, 0x03);
    EXPECT_EQ(b->sensorPollMs, 1000);
    EXPECT_EQ(b->readingFormat, ReadingFormat::byte0);
    EXPECT_TRUE(b->thresholds.empty());

    // An unknown class leaves a constructed but uninitialised sensor.
    IpmbSensor* c = created.at("Em C Bad").get();
    ASSERT_NE(c, nullptr);
    EXPECT_EQ(c->type, IpmbType::none);
    EXPECT_EQ(c->subType, IpmbSubType::none);

    // A second pass replaces existing sensors with fresh objects.
    created.at("Em A Temp")->errorCount = 42;
    createSensors(io, *server, created, conn);
    ASSERT_TRUE(runUntil([&created] {
        return created.at("Em A Temp")->errorCount == 0;
    }));
    EXPECT_EQ(created.size(), 3U);

    created.clear();
    test_bus::runFor(io, 50ms);
    for (auto& iface : ifaces)
    {
        emServer.remove_interface(iface);
    }
}

TEST_F(IpmbBusTest, InterfaceRemoved_IpmbDeviceInterface_RemovesMatching)
{
    const std::string otherPath =
        "/xyz/openbmc_project/inventory/system/board/OtherBoard";
    boost::container::flat_map<std::string, std::shared_ptr<IpmbSensor>>
        tracked;
    tracked["Keep"] = makeSensor("Keep", "temperature", {}, 100.0F, otherPath);
    tracked["Drop"] = makeSensor("Drop");

    // Only the SDR device interface is matched; removing the IpmbSensor
    // configuration interface keeps the sensor.
    auto sensorIfaceGone = interfacesRemovedMessage(
        boardPath, {"xyz.openbmc_project.Configuration.IpmbSensor"});
    interfaceRemoved(sensorIfaceGone, tracked);
    EXPECT_EQ(tracked.size(), 2U);

    auto deviceIfaceGone = interfacesRemovedMessage(
        boardPath, {"x.Unrelated", sdrConfigInterface});
    interfaceRemoved(deviceIfaceGone, tracked);
    ASSERT_EQ(tracked.size(), 1U);
    EXPECT_TRUE(tracked.contains("Keep"));
}

// ---------------------------------------------------------------------------
// IpmbSensorMain.cpp signal handlers
// ---------------------------------------------------------------------------

TEST_F(IpmbBusTest, ReinitSensors_HostRunning_ResendsInitAfterDelay)
{
    auto vr = makeSensor("Reinit VR");
    configure(*vr, "PxeBridgeTemp", "temperature");
    vr->init();
    ASSERT_TRUE(runUntil([this] { return countRequests(isInitRequest) == 1; }));

    ::sensors["Reinit VR"] = vr;
    ::sensors["Empty Slot"] = nullptr;

    const std::string running =
        "xyz.openbmc_project.State.Host.HostState.Running";

    // Without the timer main() creates, the handler bails out.
    initCmdTimer.reset();
    auto noTimer = hostStateMessage(power::property, running);
    reinitSensors(noTimer);

    initCmdTimer = std::make_unique<boost::asio::steady_timer>(io);
    auto otherProp = hostStateMessage("RequestedHostTransition", running);
    reinitSensors(otherProp);
    auto off = hostStateMessage(power::property,
                                "xyz.openbmc_project.State.Host.HostState.Off");
    reinitSensors(off);
    EXPECT_EQ(initCmdTimer->expiry(), boost::asio::steady_timer::time_point{});

    // The second Running restarts the 2 s timer and aborts the first wait.
    auto first = hostStateMessage(power::property, running);
    reinitSensors(first);
    auto second = hostStateMessage(power::property, running);
    reinitSensors(second);
    EXPECT_NE(initCmdTimer->expiry(), boost::asio::steady_timer::time_point{});

    test_bus::runFor(io, 1500ms);
    EXPECT_EQ(countRequests(isInitRequest), 1U);
    ASSERT_TRUE(
        runUntil([this] { return countRequests(isInitRequest) == 2; }, 3s));
    test_bus::runFor(io, 100ms);
    EXPECT_EQ(countRequests(isInitRequest), 2U);
}

TEST_F(IpmbBusTest, SdrHandler_BusProperty_QueriesRepositoryInfo)
{
    responder = sdrResponder({}, 0);

    auto noBus = configChangedMessage({{"Name", std::string("dev")}});
    sdrHandler(sdrsensor, noBus, conn);
    test_bus::runFor(io, 100ms);
    EXPECT_TRUE(requests.empty());

    auto withBus = configChangedMessage({{"Bus", uint64_t{5}}});
    sdrHandler(sdrsensor, withBus, conn);
    ASSERT_TRUE(runUntil([this] { return !requests.empty(); }));
    test_bus::runFor(io, 100ms);

    // sdrHandler fills a by-value copy of the map, so the device is gone by
    // the time the reply arrives and the chain stops after one request.
    ASSERT_EQ(requests.size(), 1U);
    EXPECT_EQ(requests[0].address, 5 << 2);
    EXPECT_EQ(requests[0].netfn, sdr::netfnStorageReq);
    EXPECT_EQ(requests[0].cmd, sdr::cmdStorageGetSdrInfo);
    EXPECT_TRUE(sdrsensor.empty());
    EXPECT_FALSE(sensorRecord.contains(5));
}

// ---------------------------------------------------------------------------
// IpmbSDRDevice request chain
// ---------------------------------------------------------------------------

TEST_F(IpmbBusTest, SdrChain_FourRecords_StoresType01Thresholds)
{
    constexpr uint8_t bus = 3;

    SdrSpec a;
    a.nextId = 1;
    a.number = 0x11;
    a.m = 2;
    a.b = 10;
    a.rbExp = 0x01; // B exponent 1, R exponent 0
    a.upperCrit = 50;
    a.lowerCrit = 5;
    a.unit = 1;
    a.capability = 0x0d;
    a.negHandle = 0x80;
    a.name = "CPU0";

    SdrSpec b;
    b.nextId = 2;
    b.number = 0x22;
    b.m = 0;
    b.mTol = 0x40;  // M = 0x100
    b.b = 0;
    b.bAcc = 0x80;  // B = 0x200
    b.rbExp = 0xff; // both exponents -1 in two's complement
    b.upperCrit = 10;
    b.lowerCrit = 0;
    b.unit = 4;
    b.name = "VR_1";

    SdrSpec compact;
    compact.nextId = 3;
    compact.type = 2;
    compact.number = 0x33;
    compact.name = "DISC";

    SdrSpec nonLinear;
    nonLinear.nextId = 0xffff;
    nonLinear.number = 0x44;
    nonLinear.linear = 1;
    nonLinear.name = "NLIN";

    responder = sdrResponder({{0, makeSdrRecord(a)},
                              {1, makeSdrRecord(b)},
                              {2, makeSdrRecord(compact)},
                              {3, makeSdrRecord(nonLinear)}},
                             4);

    auto device = std::make_shared<IpmbSDRDevice>(conn, bus);
    device->getSDRRepositoryInfo();

    // Info + reserve + 4 records x 4 chunks.
    constexpr size_t total = 18;
    ASSERT_TRUE(runUntil([this] { return requests.size() >= total; }));
    test_bus::runFor(io, 100ms);
    ASSERT_EQ(requests.size(), total);

    EXPECT_EQ(requests[0].address, bus << 2);
    EXPECT_EQ(requests[0].netfn, sdr::netfnStorageReq);
    EXPECT_EQ(requests[0].lun, 0);
    EXPECT_EQ(requests[0].cmd, sdr::cmdStorageGetSdrInfo);
    EXPECT_EQ(requests[1].cmd, sdr::cmdStorageReserveSdr);
    EXPECT_EQ(requests[2].cmd, sdr::cmdStorageGetSdr);
    EXPECT_EQ(requests[2].data,
              (std::vector<uint8_t>{reserveLsb, reserveMsb, 0, 0, 0, 16}));
    EXPECT_EQ(requests[5].data,
              (std::vector<uint8_t>{reserveLsb, reserveMsb, 0, 0, 48, 16}));
    // The second record is addressed by the first record's next ID.
    EXPECT_EQ(requests[6].data,
              (std::vector<uint8_t>{reserveLsb, reserveMsb, 1, 0, 0, 16}));

    ASSERT_EQ(sensorRecord[bus].size(), 2U);
    const SensorInfo cpu = sensorRecord[bus][0];
    EXPECT_EQ(cpu.sensorReadName, "CPU0");
    EXPECT_EQ(cpu.sensorUnit, 1);
    EXPECT_EQ(cpu.sensorNumber, 0x11);
    EXPECT_EQ(cpu.sensCap, 0x0c);
    // ((M * raw) + B * 10^1) * 10^0
    EXPECT_DOUBLE_EQ(cpu.thresUpperCri, 200.0);
    EXPECT_DOUBLE_EQ(cpu.thresLowerCri, 110.0);

    const SensorInfo vr = sensorRecord[bus][1];
    EXPECT_EQ(vr.sensorReadName, "VR_1");
    EXPECT_EQ(vr.sensorUnit, 4);
    EXPECT_EQ(vr.sensCap, 0);
    // A negative B exponent ends up positive (magnitude only); R exponent is
    // -1: ((256 * raw) + 512 * 10) * 0.1
    EXPECT_DOUBLE_EQ(vr.thresUpperCri, 768.0);
    EXPECT_DOUBLE_EQ(vr.thresLowerCri, 512.0);

    ASSERT_EQ(sensorValRecord[bus].size(), 2U);
    const SensorValConversion cpuConv = sensorValRecord[bus][0x11];
    EXPECT_EQ(cpuConv.mValue, 2);
    EXPECT_DOUBLE_EQ(cpuConv.bValue, 100.0);
    EXPECT_DOUBLE_EQ(cpuConv.expoVal, 1.0);
    EXPECT_EQ(cpuConv.negRead, 0x80);
    const SensorValConversion vrConv = sensorValRecord[bus][0x22];
    EXPECT_EQ(vrConv.mValue, 256);
    EXPECT_DOUBLE_EQ(vrConv.bValue, 5120.0);
    EXPECT_DOUBLE_EQ(vrConv.expoVal, 0.1);

    EXPECT_EQ(device->validRecordCount, 4);
    EXPECT_EQ(device->nextRecordIDLSB, 0);
    EXPECT_EQ(device->nextRecordIDMSB, 0);
    EXPECT_EQ(device->iCnt, 0);
    EXPECT_TRUE(device->sdrData.empty());
}

TEST_F(IpmbBusTest, SdrChain_StageFailure_StopsChain)
{
    constexpr uint8_t bus = 2;
    SdrSpec only;
    only.name = "ONLY";
    const std::map<uint16_t, std::vector<uint8_t>> records{
        {0, makeSdrRecord(only)}};

    const std::array<std::pair<uint8_t, size_t>, 3> stages{{
        {sdr::cmdStorageGetSdrInfo, 1},
        {sdr::cmdStorageReserveSdr, 2},
        {sdr::cmdStorageGetSdr, 3},
    }};
    for (const auto& [stageCmd, expected] : stages)
    {
        for (Failure failure :
             {Failure::dbusError, Failure::badStatus, Failure::shortData})
        {
            SCOPED_TRACE(testing::Message()
                         << "cmd " << static_cast<int>(stageCmd) << " failure "
                         << static_cast<int>(failure));
            requests.clear();
            sensorRecord.clear();
            responder = failAt(sdrResponder(records, 1), stageCmd, failure);

            auto device = std::make_shared<IpmbSDRDevice>(conn, bus);
            device->getSDRRepositoryInfo();
            ASSERT_TRUE(runUntil([this, expected] {
                return requests.size() >= expected;
            }));
            test_bus::runFor(io, 60ms);
            EXPECT_EQ(requests.size(), expected);
            EXPECT_FALSE(sensorRecord.contains(bus));
        }
    }
}

TEST_F(IpmbBusTest, SdrChain_DeviceDestroyedBeforeReply_ReplyIgnored)
{
    constexpr uint8_t bus = 1;
    SdrSpec only;
    only.name = "LOST";
    responder = sdrResponder({{0, makeSdrRecord(only)}}, 1);

    const std::array<std::pair<uint8_t, size_t>, 3> stages{{
        {sdr::cmdStorageGetSdrInfo, 1},
        {sdr::cmdStorageReserveSdr, 2},
        {sdr::cmdStorageGetSdr, 3},
    }};
    for (const auto& [stageCmd, expected] : stages)
    {
        SCOPED_TRACE(static_cast<int>(stageCmd));
        requests.clear();
        auto device = std::make_shared<IpmbSDRDevice>(conn, bus);
        onRequest = [this, &device, cmd = stageCmd](const IpmbRequest& req) {
            if (req.cmd == cmd)
            {
                boost::asio::post(io, [&device] { device.reset(); });
            }
        };
        device->getSDRRepositoryInfo();
        ASSERT_TRUE(runUntil([&device] { return device == nullptr; }));
        test_bus::runFor(io, 60ms);
        onRequest = nullptr;
        EXPECT_EQ(requests.size(), expected);
        EXPECT_FALSE(sensorRecord.contains(bus));
    }
}

} // namespace
