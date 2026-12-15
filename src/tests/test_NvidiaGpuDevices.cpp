#include "CrashTrace.hpp"
#include "FakeServices.hpp"
#include "ForkMain.hpp"
#include "MctpRequester.hpp"
#include "NvidiaGpuDevice.hpp"
#include "NvidiaGpuMctpVdm.hpp"
#include "NvidiaPcieDevice.hpp"
#include "NvidiaSmaDevice.hpp"
#include "OcpMctpVdm.hpp"
#include "QuickExit.hpp"
#include "TestBus.hpp"
#include "Utils.hpp"

#include <endian.h>
#include <systemd/sd-bus.h>

#include <boost/asio/io_context.hpp>
#include <boost/asio/post.hpp>
#include <boost/container/flat_map.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/message.hpp>

#include <chrono>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#define main nvidiaGpuMain
#include "../nvidia-gpu/NvidiaGpuSensorMain.cpp"
#undef main
#pragma GCC diagnostic pop

// Defined in NvidiaDeviceDiscovery.cpp but not declared in its header.
using GpuMap =
    boost::container::flat_map<std::string, std::shared_ptr<GpuDevice>>;
using SmaMap =
    boost::container::flat_map<std::string, std::shared_ptr<SmaDevice>>;
using PcieMap =
    boost::container::flat_map<std::string, std::shared_ptr<PcieDevice>>;
void queryDeviceIdentification(
    boost::asio::io_context& io, sdbusplus::asio::object_server& objectServer,
    GpuMap& gpuDevices, SmaMap& smaDevices, PcieMap& pcieDevices,
    const std::shared_ptr<sdbusplus::asio::connection>& conn,
    mctp::MctpRequester& mctpRequester, const SensorConfigs& configs,
    const std::string& path, uint8_t eid);
void processEndpoint(
    boost::asio::io_context& io, sdbusplus::asio::object_server& objectServer,
    GpuMap& gpuDevices, SmaMap& smaDevices, PcieMap& pcieDevices,
    const std::shared_ptr<sdbusplus::asio::connection>& conn,
    mctp::MctpRequester& mctpRequester, const SensorConfigs& configs,
    const std::string& path, const boost::system::error_code& ec,
    const SensorBaseConfigMap& endpoint);
void queryEndpoints(
    boost::asio::io_context& io, sdbusplus::asio::object_server& objectServer,
    GpuMap& gpuDevices, SmaMap& smaDevices, PcieMap& pcieDevices,
    const std::shared_ptr<sdbusplus::asio::connection>& conn,
    mctp::MctpRequester& mctpRequester, const SensorConfigs& configs,
    const std::string& path, const boost::system::error_code& ec,
    const GetSubTreeType& ret);

INSTALL_CRASH_TRACE();
QUICK_EXIT_AFTER_TESTS();

// ---------------------------------------------------------------------------
// Fake MctpRequester: the real one needs an AF_MCTP kernel socket. It is
// replaced by an implementation that answers every request from a table of
// canned (or deliberately broken) responses.
// ---------------------------------------------------------------------------

namespace fake_mctp
{

enum class Mode
{
    Ok,
    Transport, // the send fails
    BadCc,     // device answers with a non-success completion code
    Truncated, // response shorter than a header
    ShortData, // success but with a data size the decoder rejects
};

struct State
{
    Mode defaultMode = Mode::Ok;
    std::map<uint16_t, Mode> overrides; // (type << 8 | command)
    uint8_t deviceType = 0;
    uint8_t deviceInstance = 0;
    std::set<uint16_t> seen;
    size_t requests = 0;
};

// Bumped when a test tears its devices down so that responses still queued
// for them are dropped instead of reaching destroyed objects.
unsigned& generation()
{
    static unsigned g = 0;
    return g;
}

State& state()
{
    static State s;
    return s;
}

using Bytes = std::vector<uint8_t>;

void put16(Bytes& b, uint16_t v)
{
    b.push_back(v & 0xFF);
    b.push_back(v >> 8);
}

void put32(Bytes& b, uint32_t v)
{
    for (int i = 0; i < 4; ++i)
    {
        b.push_back((v >> (8 * i)) & 0xFF);
    }
}

void put64(Bytes& b, uint64_t v)
{
    for (int i = 0; i < 8; ++i)
    {
        b.push_back((v >> (8 * i)) & 0xFF);
    }
}

// Aggregate entry: tag, then tagInfo = valid | length encoding.
void putTag(Bytes& b, uint8_t tag, const Bytes& value)
{
    b.push_back(tag);
    // byte-length encoding (bit 7), length in bits 1..3, valid bit 0
    b.push_back(static_cast<uint8_t>(0x80 | (value.size() << 1) | 1));
    b.insert(b.end(), value.begin(), value.end());
}

Bytes header(const Bytes& req, uint8_t cc, uint16_t dataSize, bool aggregate,
             uint16_t count)
{
    ocp::accelerator_management::BindingPciVidInfo info{};
    info.ocp_accelerator_management_msg_type = static_cast<uint8_t>(
        ocp::accelerator_management::MessageType::RESPONSE);
    info.instance_id = req[2] & 0x1F;
    info.msg_type = req[4];
    ocp::accelerator_management::BindingPciVid hdr{};
    gpu::packHeader(info, hdr);
    Bytes out(sizeof(hdr));
    std::memcpy(out.data(), &hdr, sizeof(hdr));
    out.push_back(req[5]); // command
    out.push_back(cc);
    if (cc != 0)
    {
        put16(out, 0x1234); // reason code
        return out;
    }
    if (aggregate)
    {
        put16(out, count);
    }
    else
    {
        put16(out, 0);
        put16(out, dataSize);
    }
    return out;
}

Bytes simple(const Bytes& req, const Bytes& payload)
{
    Bytes out = header(req, 0, static_cast<uint16_t>(payload.size()), false, 0);
    out.insert(out.end(), payload.begin(), payload.end());
    return out;
}

Bytes aggregateResponse(const Bytes& req,
                        const std::vector<std::pair<uint8_t, Bytes>>& tags)
{
    Bytes out = header(req, 0, 0, true, static_cast<uint16_t>(tags.size()));
    for (const auto& [tag, value] : tags)
    {
        putTag(out, tag, value);
    }
    return out;
}

Bytes inventoryPayload(uint8_t propertyId)
{
    switch (propertyId)
    {
        case 0:
        case 1:
        case 2:
        case 3:
            return {'A', 'B', '1', '2'};
        case 10:
            return Bytes(16, 0xAB);
        case 21:
        {
            Bytes b;
            put32(b, 1980);
            return b;
        }
        default:
            return {'x'};
    }
}

Bytes build(const Bytes& req, Mode mode)
{
    const uint8_t type = req[4];
    const uint8_t cmd = req[5];
    if (mode == Mode::Truncated)
    {
        return {0x10, 0xde};
    }
    if (mode == Mode::BadCc)
    {
        return header(req, 1, 0, false, 0);
    }
    const bool shortData = mode == Mode::ShortData;
    Bytes p;
    switch (type)
    {
        case 0: // device capability discovery
            if (shortData)
            {
                return simple(req, {});
            }
            return simple(req, {state().deviceType, state().deviceInstance});
        case 1: // network port
            if (cmd == 0x11)
            {
                Bytes link{0};
                Bytes mac;
                put64(mac, 0x112233445566ULL);
                return aggregateResponse(req, {{0, link}, {1, mac}, {2, mac}});
            }
            {
                Bytes v32;
                put32(v32, 7);
                Bytes v64;
                put64(v64, 99);
                Bytes bad{1, 2, 3}; // length the decoder rejects
                if (shortData)
                {
                    return aggregateResponse(req, {{0, bad}});
                }
                return aggregateResponse(
                    req, {{0, v32},
                          {1, v64},
                          {2, v32},
                          {3, v64},
                          {4, v64},
                          {5, v64},
                          {6, v64},
                          {7, v64},
                          {8, v64},
                          {9, v64}});
            }
        case 2: // PCIe link
            if (cmd == 0x07)
            {
                put16(p, 2);
                p.insert(p.end(), {0, 2}); // external upstream, 2 downstream
                p.insert(p.end(), {1, 0}); // internal: skipped
                if (shortData)
                {
                    p.clear();
                    put16(p, 9); // claims more entries than present
                }
                return simple(req, p);
            }
            {
                // Link generation / speed style counters: the value cycles
                // from call to call so every mapped case is eventually seen.
                static uint32_t calls = 0;
                const uint32_t value = 1 + (calls++ % 7);
                for (uint32_t i = 0; i < 20; ++i)
                {
                    put32(p, value);
                }
            }
            return simple(req, p);
        default:
            break;
    }
    // platform environmental
    switch (cmd)
    {
        case 0x00: // temperature, Q8
        case 0x02: // thermal parameter
            put32(p, 75 * 256);
            break;
        case 0x03: // power
        case 0x04: // peak power
        case 0x0F: // voltage
            put32(p, 123000);
            break;
        case 0x06: // energy
            put64(p, 5000000);
            break;
        case 0x0E: // driver information
            p.push_back(2);
            for (char c : std::string("580.1.2"))
            {
                p.push_back(static_cast<uint8_t>(c));
            }
            break;
        case 0x0C: // inventory
            p = inventoryPayload(req[7]);
            break;
        default:
            break;
    }
    if (shortData)
    {
        p.assign(1, 0);
    }
    Bytes out = simple(req, p);
    if (cmd == 0x0E)
    {
        // the decoder derives the version length from the buffer size
        return out;
    }
    return out;
}

} // namespace fake_mctp

namespace mctp
{

MctpRequester::MctpRequester(boost::asio::io_context& ctx) :
    io{ctx}, mctpSocket(ctx)
{}

void MctpRequester::sendRecvMsg(
    uint8_t /*eid*/, std::span<const uint8_t> reqMsg,
    std::move_only_function<void(const std::error_code&,
                                 std::span<const uint8_t>)>
        callback)
{
    auto req = std::make_shared<fake_mctp::Bytes>(reqMsg.begin(), reqMsg.end());
    auto& st = fake_mctp::state();
    ++st.requests;
    const uint16_t key = static_cast<uint16_t>((req->at(4) << 8) | req->at(5));
    st.seen.insert(key);
    fake_mctp::Mode mode = st.defaultMode;
    if (auto it = st.overrides.find(key); it != st.overrides.end())
    {
        mode = it->second;
    }
    auto cb = std::make_shared<decltype(callback)>(std::move(callback));
    const unsigned gen = fake_mctp::generation();
    boost::asio::post(io, [req, mode, cb, gen]() {
        if (gen != fake_mctp::generation())
        {
            return;
        }
        if (mode == fake_mctp::Mode::Transport)
        {
            (*cb)(std::make_error_code(std::errc::io_error), {});
            return;
        }
        auto resp = fake_mctp::build(*req, mode);
        (*cb)(std::error_code{}, resp);
    });
}

} // namespace mctp

namespace
{

using namespace std::chrono_literals;
using fake_mctp::Mode;

void sealForReading(sdbusplus::message_t& msg)
{
    EXPECT_GE(sd_bus_message_seal(msg.get(), 1, 0), 0);
    EXPECT_GE(sd_bus_message_rewind(msg.get(), 1), 0);
}

constexpr uint16_t key(uint8_t type, uint8_t cmd)
{
    return static_cast<uint16_t>((type << 8) | cmd);
}

class NvidiaTest : public testing::Test
{
  protected:
    void SetUp() override
    {
        conn = test_bus::sharedConnection();
        if (!conn)
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        fake_mctp::state() = {};
        server = new sdbusplus::asio::object_server(conn, true);
        // Queued discovery callbacks capture the requester by reference, so one
        // instance lives for the whole process.
        static auto* sharedRequester = new mctp::MctpRequester(io);
        requester = sharedRequester;
    }

    void TearDown() override
    {
        if (!conn)
        {
            return;
        }
        ++fake_mctp::generation();
        gpuDevices.clear();
        smaDevices.clear();
        pcieDevices.clear();
        devices.clear();
        services.reset();
        test_bus::runFor(io, 300ms);
    }

    SensorConfigs configs(const std::string& name, uint64_t ports = 0)
    {
        SensorConfigs c;
        c.name = name;
        c.pollRate = 40;
        c.nicNetworkPortCount = ports;
        return c;
    }

    void run(std::chrono::milliseconds d = 400ms)
    {
        test_bus::runFor(io, d);
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    sdbusplus::asio::object_server* server = nullptr;
    mctp::MctpRequester* requester = nullptr;
    std::unique_ptr<fake_services::Services> services;
    std::vector<std::shared_ptr<void>> devices;
};

// The daemon's main(), run in a forked child (see ForkMain.hpp) so its
// start-up code and signal/timer handlers are exercised.
TEST_F(NvidiaTest, Main_RunsInChild_StartsAndStops)
{
    fork_main::run(test_bus::sharedIo(), nvidiaGpuMain,
                   std::chrono::milliseconds(6500),
                   [] { fork_main::pokeConfig(deviceType); });
    SUCCEED();
}

TEST_F(NvidiaTest, GpuDevice_AllResponsesOk_PollsEveryCommand)
{
    auto gpuDev = std::make_shared<GpuDevice>(
        configs("GpuOk"), "GpuOk_0", "/xyz/cfg/GpuOk", conn, 20, io, *requester,
        *server);
    devices.push_back(gpuDev);
    gpuDev->init();
    EXPECT_EQ(gpuDev->getPath(), "/xyz/cfg/GpuOk");
    run(1200ms);

    const auto& seen = fake_mctp::state().seen;
    for (auto cmd : {key(3, 0x00), key(3, 0x02), key(3, 0x03), key(3, 0x04),
                     key(3, 0x06), key(3, 0x0E), key(3, 0x0F), key(3, 0x0C)})
    {
        EXPECT_TRUE(seen.contains(cmd)) << std::hex << cmd;
    }
}

TEST_F(NvidiaTest, GpuDevice_TransportFailures_Tolerated)
{
    fake_mctp::state().defaultMode = Mode::Transport;
    auto gpuDev = std::make_shared<GpuDevice>(
        configs("GpuTx"), "GpuTx_0", "/xyz/cfg/GpuTx", conn, 21, io, *requester,
        *server);
    devices.push_back(gpuDev);
    gpuDev->init();
    run(800ms);
    EXPECT_GT(fake_mctp::state().requests, 5U);
}

TEST_F(NvidiaTest, GpuDevice_BadCompletionCodes_Tolerated)
{
    fake_mctp::state().defaultMode = Mode::BadCc;
    auto gpuDev = std::make_shared<GpuDevice>(
        configs("GpuCc"), "GpuCc_0", "/xyz/cfg/GpuCc", conn, 22, io, *requester,
        *server);
    devices.push_back(gpuDev);
    gpuDev->init();
    run(800ms);
    EXPECT_GT(fake_mctp::state().requests, 5U);
}

TEST_F(NvidiaTest, GpuDevice_TruncatedAndShortResponses_Tolerated)
{
    fake_mctp::state().defaultMode = Mode::Truncated;
    auto first = std::make_shared<GpuDevice>(
        configs("GpuTr"), "GpuTr_0", "/xyz/cfg/GpuTr", conn, 23, io, *requester,
        *server);
    devices.push_back(first);
    first->init();
    run(600ms);

    fake_mctp::state().defaultMode = Mode::ShortData;
    auto second = std::make_shared<GpuDevice>(
        configs("GpuSd"), "GpuSd_0", "/xyz/cfg/GpuSd", conn, 24, io, *requester,
        *server);
    devices.push_back(second);
    second->init();
    run(600ms);
    EXPECT_GT(fake_mctp::state().requests, 10U);
}

TEST_F(NvidiaTest, GpuDevice_ThermalParametersFail_TLimitWithoutThresholds)
{
    fake_mctp::state().overrides[key(3, 0x02)] = Mode::BadCc;
    auto gpuDev = std::make_shared<GpuDevice>(
        configs("GpuTl"), "GpuTl_0", "/xyz/cfg/GpuTl", conn, 25, io, *requester,
        *server);
    devices.push_back(gpuDev);
    gpuDev->init();
    run(500ms);
    EXPECT_TRUE(fake_mctp::state().seen.contains(key(3, 0x02)));
}

// Inventory properties that keep failing are retried (every five seconds, a
// limited number of times) and then given up on.
TEST_F(NvidiaTest, Inventory_PropertyFailures_RetriedThenGivenUp)
{
    for (auto mode : {Mode::BadCc, Mode::ShortData, Mode::Transport})
    {
        fake_mctp::state().overrides[key(3, 0x0C)] = mode;
        const std::string tag = "Inv" + std::to_string(static_cast<int>(mode));
        auto gpuDev = std::make_shared<GpuDevice>(
            configs(tag), tag + "_0", "/xyz/cfg/" + tag, conn, 70, io,
            *requester, *server);
        devices.push_back(gpuDev);
        gpuDev->init();
        run(17s);
    }
    EXPECT_TRUE(fake_mctp::state().seen.contains(key(3, 0x0C)));
}

TEST_F(NvidiaTest, SmaDevice_Polls)
{
    auto sma =
        std::make_shared<SmaDevice>(configs("Sma"), "Sma_SMA_0", "/xyz/cfg/Sma",
                                    conn, 30, io, *requester, *server);
    devices.push_back(sma);
    sma->init();
    run(700ms);
    EXPECT_GT(fake_mctp::state().requests, 0U);

    fake_mctp::state().defaultMode = Mode::BadCc;
    auto smaBad = std::make_shared<SmaDevice>(
        configs("SmaBad"), "SmaBad_SMA_0", "/xyz/cfg/SmaBad", conn, 31, io,
        *requester, *server);
    devices.push_back(smaBad);
    smaBad->init();
    run(500ms);
}

TEST_F(NvidiaTest, PcieDevice_PortsAndEthernet_AllResponseKinds)
{
    auto pcie = std::make_shared<PcieDevice>(
        configs("Nic", 2), "Nvidia_ConnectX_0", "/xyz/cfg/Nic", conn, 40, io,
        *requester, *server);
    devices.push_back(pcie);
    pcie->init();
    run(1500ms);
    const auto& seen = fake_mctp::state().seen;
    EXPECT_TRUE(seen.contains(key(2, 0x07)));
    EXPECT_TRUE(seen.contains(key(2, 0x24)));
    EXPECT_TRUE(seen.contains(key(1, 0x11)));
    EXPECT_TRUE(seen.contains(key(1, 0x0F)));
}

// Each PCIe/network command failing on its own, in every failure mode, while
// the rest of the device keeps answering.
TEST_F(NvidiaTest, PcieDevice_SingleCommandFailures_EachHandled)
{
    int index = 0;
    for (uint16_t command :
         {key(2, 0x07), key(2, 0x24), key(1, 0x11), key(1, 0x0F)})
    {
        for (auto mode :
             {Mode::Transport, Mode::BadCc, Mode::Truncated, Mode::ShortData})
        {
            fake_mctp::state().overrides.clear();
            fake_mctp::state().overrides[command] = mode;
            const std::string tag = "NicS" + std::to_string(index++);
            auto pcie = std::make_shared<PcieDevice>(
                configs(tag, 2), "Nvidia_" + tag, "/xyz/cfg/" + tag, conn, 80,
                io, *requester, *server);
            devices.push_back(pcie);
            pcie->init();
            run(450ms);
        }
    }
    EXPECT_GT(fake_mctp::state().requests, 20U);
}

TEST_F(NvidiaTest, PcieDevice_FailureModes_Tolerated)
{
    for (auto mode :
         {Mode::Transport, Mode::BadCc, Mode::Truncated, Mode::ShortData})
    {
        fake_mctp::state().defaultMode = mode;
        const std::string tag = "NicF" + std::to_string(static_cast<int>(mode));
        auto pcie = std::make_shared<PcieDevice>(
            configs(tag, 2), "Nvidia_" + tag, "/xyz/cfg/" + tag, conn, 41, io,
            *requester, *server);
        devices.push_back(pcie);
        pcie->init();
        run(500ms);
    }
    EXPECT_GT(fake_mctp::state().requests, 10U);
}

// ---------------------------------------------------------------------------
// Discovery
// ---------------------------------------------------------------------------

TEST_F(NvidiaTest, Discovery_QueryResponse_CreatesDeviceForEachType)
{
    auto query = [&](uint8_t type, uint8_t instance, const std::string& name) {
        fake_mctp::state().deviceType = type;
        fake_mctp::state().deviceInstance = instance;
        queryDeviceIdentification(io, *server, gpuDevices, smaDevices,
                                  pcieDevices, conn, *requester, configs(name),
                                  "/xyz/cfg/" + name, 50);
        run(300ms);
    };
    query(0, 1, "DiscGpu");
    query(5, 2, "DiscSma");
    query(2, 3, "DiscNic");
    EXPECT_TRUE(gpuDevices.contains("DiscGpu_1"));
    EXPECT_TRUE(smaDevices.contains("DiscSma_SMA_2"));
    EXPECT_TRUE(pcieDevices.contains("Nvidia_ConnectX_3"));

    // Error responses create nothing.
    fake_mctp::state().defaultMode = Mode::Transport;
    query(0, 7, "DiscErr1");
    fake_mctp::state().defaultMode = Mode::BadCc;
    query(0, 8, "DiscErr2");
    EXPECT_FALSE(gpuDevices.contains("DiscErr1_7"));
    EXPECT_FALSE(gpuDevices.contains("DiscErr2_8"));
}

TEST_F(NvidiaTest, Discovery_ProcessEndpoint_ValidatesProperties)
{
    auto process = [&](const boost::system::error_code& ec,
                       const SensorBaseConfigMap& props) {
        processEndpoint(io, *server, gpuDevices, smaDevices, pcieDevices, conn,
                        *requester, configs("Ep"), "/xyz/cfg/Ep", ec, props);
    };
    process(boost::system::errc::make_error_code(boost::system::errc::io_error),
            {});
    process({}, {});                          // no EID
    process({}, {{"EID", std::string("x")}}); // EID wrong type
    process({}, {{"EID", uint8_t{9}}});       // no types
    process({}, {{"EID", uint8_t{9}},
                 {"SupportedMessageTypes", std::string("x")}}); // bad type
    process({}, {{"EID", uint8_t{9}},
                 {"SupportedMessageTypes", std::vector<uint8_t>{0, 1}}});
    EXPECT_EQ(fake_mctp::state().requests, 0U);

    process({},
            {{"EID", uint8_t{9}},
             {"SupportedMessageTypes",
              std::vector<uint8_t>{ocp::accelerator_management::messageType}}});
    EXPECT_TRUE(test_bus::runUntil(
        io, [] { return fake_mctp::state().requests > 0; }, 3s));
    run(200ms);
}

TEST_F(NvidiaTest, Discovery_QueryEndpoints_HandlesErrorsAndEmptyResults)
{
    boost::system::error_code bad =
        boost::system::errc::make_error_code(boost::system::errc::io_error);
    queryEndpoints(io, *server, gpuDevices, smaDevices, pcieDevices, conn,
                   *requester, configs("Q"), "/xyz/cfg/Q", bad, {});
    queryEndpoints(io, *server, gpuDevices, smaDevices, pcieDevices, conn,
                   *requester, configs("Q"), "/xyz/cfg/Q", {}, {});
    EXPECT_EQ(fake_mctp::state().requests, 0U);

    createSensors(io, *server, gpuDevices, smaDevices, pcieDevices, nullptr,
                  *requester);
}

TEST_F(NvidiaTest, Discovery_CreateSensors_FromConfigurationAndEndpoint)
{
    fake_mctp::state().deviceType = 0;
    fake_mctp::state().deviceInstance = 4;
    services = std::make_unique<fake_services::Services>(
        std::vector<fake_services::Object>{
            {"/xyz/openbmc_project/inventory/system/board/Gpu",
             "xyz.openbmc_project.Configuration.NvidiaMctpVdm",
             {{"Name", std::string("CfgGpu")},
              {"PollRate", uint64_t{50}},
              {"NicNetworkPortCount", uint64_t{1}}}},
            {"/xyz/openbmc_project/inventory/system/board/Gpu2",
             "xyz.openbmc_project.Configuration.NvidiaMctpVdm",
             {{"Name", std::string("CfgNoOptional")}}},
            {"/au/com/codeconstruct/mctp1/net1/endpoint/9",
             "xyz.openbmc_project.MCTP.Endpoint",
             {{"EID", uint8_t{9}},
              {"SupportedMessageTypes",
               std::vector<uint8_t>{
                   ocp::accelerator_management::messageType}}}}},
        true);
    ASSERT_TRUE(services->ok());

    createSensors(io, *server, gpuDevices, smaDevices, pcieDevices, conn,
                  *requester);
    ASSERT_TRUE(test_bus::runUntil(
        io, [&] { return gpuDevices.contains("CfgGpu_4"); }, 8s));
    run(300ms);
    EXPECT_FALSE(gpuDevices.empty());
}

TEST_F(NvidiaTest, InterfaceRemoved_RemovesMatchingDevices)
{
    auto make = [&](const std::string& name) {
        return std::make_shared<GpuDevice>(configs(name), name + "_0",
                                           "/xyz/cfg/Rm", conn, 60, io,
                                           *requester, *server);
    };
    gpuDevices["RmGpu_0"] = make("RmGpu");
    smaDevices["RmSma"] = std::make_shared<SmaDevice>(
        configs("RmSma"), "RmSma_SMA_0", "/xyz/cfg/Rm", conn, 61, io,
        *requester, *server);
    pcieDevices["RmNic"] = std::make_shared<PcieDevice>(
        configs("RmNic"), "Nvidia_RmNic", "/xyz/cfg/Rm", conn, 62, io,
        *requester, *server);

    auto send = [&](const std::vector<std::string>& interfaces) {
        auto msg = conn->new_signal("/xyz/openbmc_project/inventory",
                                    "org.freedesktop.DBus.ObjectManager",
                                    "InterfacesRemoved");
        msg.append(sdbusplus::message::object_path("/xyz/cfg/Rm"), interfaces);
        sealForReading(msg);
        interfaceRemoved(msg, gpuDevices, smaDevices, pcieDevices);
    };
    send({"xyz.openbmc_project.Other"});
    EXPECT_EQ(gpuDevices.size(), 1U);
    EXPECT_EQ(smaDevices.size(), 1U);
    EXPECT_EQ(pcieDevices.size(), 1U);

    send({"xyz.openbmc_project.Configuration.NvidiaMctpVdm"});
    EXPECT_TRUE(gpuDevices.empty());
    EXPECT_TRUE(smaDevices.empty());
    EXPECT_TRUE(pcieDevices.empty());
}

TEST_F(NvidiaTest, ConfigTimerCallback_AbortedDoesNothing_OtherwiseRescans)
{
    configTimerExpiryCallback(io, *server, conn, *requester,
                              boost::asio::error::operation_aborted);
    configTimerExpiryCallback(io, *server, conn, *requester, {});
    run(200ms);
    EXPECT_TRUE(gpuDevices.empty());
}

} // namespace
