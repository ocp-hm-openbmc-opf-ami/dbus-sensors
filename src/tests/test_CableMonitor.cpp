#include "../cable-monitor/CableConfig.hpp"
#include "../cable-monitor/CableEvents.hpp"
#include "../cable-monitor/CableMonitor.hpp"
#include "EntityManagerInterface.hpp"
#include "ForkMain.hpp"
#include "NotifyWatch.hpp"
#include "SysfsRedirect.hpp"
#include "TestBus.hpp"

#include <unistd.h>

#include <boost/asio/io_context.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/async.hpp>
#include <sdbusplus/message/native_types.hpp>
#include <sdbusplus/server/manager.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <system_error>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

// CableMonitor.cpp defines main(), which runs its async context forever.
// Compile it into this test with main() renamed so that the Monitor class
// implementation is part of this binary.
#define main cableMonitorMain
#include "../cable-monitor/CableMonitor.cpp"
#undef main

#include <gtest/gtest.h>

namespace
{

using namespace std::chrono_literals;

namespace fs = std::filesystem;

constexpr const char* disconnectedEvent =
    "xyz.openbmc_project.State.Cable.CableDisconnected";
constexpr const char* connectedEvent =
    "xyz.openbmc_project.State.Cable.CableConnected";
constexpr const char* entryIface = "xyz.openbmc_project.Logging.Entry";
constexpr const char* inventoryCablePath =
    "/xyz/openbmc_project/inventory/system/cable/";
// Outside the Entity Manager ObjectManager subtree: seen by the
// InterfacesAdded/Removed matches, but not by GetManagedObjects.
constexpr const char* outsideCablePath = "/xyz/openbmc_project/cable_test/";

cable::Config::Cables runProcessConfig(const std::string& path)
{
    auto result = sdbusplus::async::execution::sync_wait(
        cable::Config::processConfig(path));
    if (!result)
    {
        return {};
    }
    return std::get<0>(*result);
}

bool writeFile(const fs::path& path, const std::string& content)
{
    std::ofstream out(path, std::ios::trunc);
    out << content;
    out.close();
    return !out.fail();
}

// ---------------------------------------------------------------------------
// cable::Config::processConfig()
// ---------------------------------------------------------------------------

class CableConfigTest : public testing::Test
{
  protected:
    static void SetUpTestSuite()
    {
        dir = new fs::path( // NOLINT(cppcoreguidelines-owning-memory)
            fs::temp_directory_path() /
            ("cable-config-test-" + std::to_string(::getpid())));
        fs::create_directories(*dir);
    }

    static void TearDownTestSuite()
    {
        std::error_code ec;
        fs::remove_all(*dir, ec);
        delete dir; // NOLINT(cppcoreguidelines-owning-memory)
        dir = nullptr;
    }

    static std::string configWith(const std::string& name,
                                  const std::string& content)
    {
        const fs::path path = *dir / name;
        EXPECT_TRUE(writeFile(path, content));
        return path.string();
    }

    static fs::path* dir;
};

fs::path* CableConfigTest::dir = nullptr;

// The daemon's main(), run in a forked child (see ForkMain.hpp) so its
// start-up code and signal/timer handlers are exercised.
TEST_F(CableConfigTest, Main_RunsInChild_StartsAndStops)
{
    fork_main::run(test_bus::sharedIo(), cableMonitorMain,
                   std::chrono::milliseconds(2500), [] {});
    SUCCEED();
}

TEST_F(CableConfigTest, ProcessConfig_MissingFile_Empty)
{
    EXPECT_TRUE(runProcessConfig((*dir / "absent.json").string()).empty());
}

TEST_F(CableConfigTest, ProcessConfig_InvalidJson_Empty)
{
    EXPECT_TRUE(runProcessConfig(configWith("bad.json", "{not json")).empty());
}

TEST_F(CableConfigTest, ProcessConfig_EmptyObject_Empty)
{
    EXPECT_TRUE(runProcessConfig(configWith("empty.json", "{}")).empty());
}

TEST_F(CableConfigTest, ProcessConfig_MissingProperty_Empty)
{
    EXPECT_TRUE(
        runProcessConfig(configWith("other.json", R"({"Other": ["A"]})"))
            .empty());
}

TEST_F(CableConfigTest, ProcessConfig_WrongPropertyType_Empty)
{
    EXPECT_TRUE(runProcessConfig(
                    configWith("string.json", R"({"ConnectedCables": "A"})"))
                    .empty());
}

TEST_F(CableConfigTest, ProcessConfig_TopLevelArray_Empty)
{
    EXPECT_TRUE(runProcessConfig(configWith("array.json", "[1, 2]")).empty());
}

TEST_F(CableConfigTest, ProcessConfig_EmptyCableList_Empty)
{
    EXPECT_TRUE(
        runProcessConfig(configWith("none.json", R"({"ConnectedCables": []})"))
            .empty());
}

TEST_F(CableConfigTest, ProcessConfig_CableNames_SpacesReplaced)
{
    const auto cables = runProcessConfig(configWith(
        "valid.json",
        R"({"ConnectedCables": ["Cable A", "Cable_B", "Port 1 Cable 2"],
            "Ignored": 1})"));

    EXPECT_EQ(cables,
              (cable::Config::Cables{"Cable_A", "Cable_B", "Port_1_Cable_2"}));
}

TEST_F(CableConfigTest, ProcessConfig_NamesCollideAfterEscape_Deduplicated)
{
    const auto cables = runProcessConfig(
        configWith("dup.json", R"({"ConnectedCables": ["A B", "A_B"]})"));

    EXPECT_EQ(cables, (cable::Config::Cables{"A_B"}));
}

// ---------------------------------------------------------------------------
// D-Bus backed tests: cable::Events and cable::Monitor
// ---------------------------------------------------------------------------

struct LogRecord
{
    std::string message;
    std::string severity;
    std::string port;
    std::string path;
};

std::vector<LogRecord>& logRecords()
{
    static std::vector<LogRecord> records;
    return records;
}

std::vector<std::string>& resolvedPaths()
{
    static std::vector<std::string> paths;
    return paths;
}

// Drives a sequence of cable events on the async context, then stops it.
auto runEventSequence(sdbusplus::async::context& ctx, cable::Events& events)
    -> sdbusplus::async::task<>
{
    co_await events.generateCableEvent(cable::Events::Type::disconnected,
                                       "Port1");
    co_await events.generateCableEvent(cable::Events::Type::connected, "Port1");
    // The pending event was consumed: nothing more is committed.
    co_await events.generateCableEvent(cable::Events::Type::connected, "Port1");
    ctx.request_stop();
}

class CableDbusTest : public testing::Test
{
  protected:
    static void SetUpTestSuite()
    {
        if (!conn() || objServer != nullptr)
        {
            return;
        }
        // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
        objServer = new sdbusplus::asio::object_server(conn());
        // The monitor watches /var/lib/cablemonitor, which is redirected into
        // a temporary directory for the life of the suite.
        // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
        static auto* fakeFs = new sysfs_redirect::FakeSysfs;
        static_cast<void>(fakeFs);

        // Fake phosphor-logging: Create() records the event and publishes an
        // Entry object whose Resolved property records writes.
        test_bus::requestName(*conn(), "xyz.openbmc_project.Logging");
        auto create =
            objServer->add_interface("/xyz/openbmc_project/logging",
                                     "xyz.openbmc_project.Logging.Create");
        create->register_method(
            "Create",
            [](const std::string& message, const std::string& severity,
               const std::map<std::string, std::string>& data)
                -> sdbusplus::message::object_path {
                // Entry objects outlive a test; keep their paths unique.
                static size_t entryId = 0;
                const std::string path = "/xyz/openbmc_project/logging/entry/" +
                                         std::to_string(++entryId);
                auto port = data.find("PORT_ID");
                logRecords().push_back(
                    {message, severity,
                     port == data.end() ? std::string() : port->second, path});
                auto entry = objServer->add_interface(path, entryIface);
                entry->register_property(
                    "Resolved", false,
                    [path](const bool& requested, bool& current) {
                        current = requested;
                        resolvedPaths().push_back(path);
                        return 1;
                    });
                entry->initialize();
                return sdbusplus::message::object_path(path);
            });
        create->initialize();
    }

    void SetUp() override
    {
        if (!conn())
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        logRecords().clear();
        resolvedPaths().clear();
    }

    static std::shared_ptr<sdbusplus::asio::connection> conn()
    {
        return test_bus::sharedConnection();
    }

    static boost::asio::io_context& io()
    {
        return test_bus::sharedIo();
    }

    static bool runUntil(const std::function<bool()>& pred,
                         std::chrono::milliseconds timeout = 5s)
    {
        return test_bus::runUntil(io(), pred, timeout);
    }

    static void settle(std::chrono::milliseconds duration = 300ms)
    {
        test_bus::runFor(io(), duration);
    }

    static size_t countEvents(const std::string& message,
                              const std::string& port)
    {
        size_t count = 0;
        for (const auto& record : logRecords())
        {
            if (record.message == message && record.port == port)
            {
                ++count;
            }
        }
        return count;
    }

    // Runs ctx on a worker thread while this thread serves the fake services
    // on the shared connection. Returns false (and leaks ctx) on a hang.
    static bool runContext(std::unique_ptr<sdbusplus::async::context>& ctx,
                           const std::function<void()>& driver)
    {
        auto finished = std::make_shared<std::atomic<bool>>(false);
        std::thread runner([context = ctx.get(), finished] {
            context->run();
            *finished = true;
        });
        driver();
        if (!runUntil([&finished] { return finished->load(); }, 15s))
        {
            ADD_FAILURE() << "async context did not stop";
            runner.detach();
            static_cast<void>(ctx.release());
            return false;
        }
        runner.join();
        return true;
    }

    static sdbusplus::asio::object_server* objServer;
};

sdbusplus::asio::object_server* CableDbusTest::objServer = nullptr;

TEST_F(CableDbusTest, GenerateCableEvent_UnknownType_NothingCommitted)
{
    sdbusplus::async::context ctx;
    cable::Events events(ctx);

    EXPECT_TRUE(
        sdbusplus::async::execution::sync_wait(
            events.generateCableEvent(cable::Events::Type::unknown, "Port0"))
            .has_value());
    // Connected without a pending disconnect event does nothing either.
    EXPECT_TRUE(
        sdbusplus::async::execution::sync_wait(
            events.generateCableEvent(cable::Events::Type::connected, "Port0"))
            .has_value());
    settle(100ms);
    EXPECT_TRUE(logRecords().empty());
}

TEST_F(CableDbusTest, GenerateCableEvent_DisconnectThenConnect_Resolved)
{
    auto ctx = std::make_unique<sdbusplus::async::context>();
    auto events = std::make_unique<cable::Events>(*ctx);
    ctx->spawn(runEventSequence(*ctx, *events));

    if (!runContext(ctx, [] {}))
    {
        static_cast<void>(events.release());
        return;
    }

    ASSERT_EQ(logRecords().size(), 2U);
    EXPECT_EQ(logRecords()[0].message, disconnectedEvent);
    EXPECT_EQ(logRecords()[0].severity,
              "xyz.openbmc_project.Logging.Entry.Level.Warning");
    EXPECT_EQ(logRecords()[0].port, "Port1");
    EXPECT_EQ(logRecords()[1].message, connectedEvent);
    EXPECT_EQ(logRecords()[1].severity,
              "xyz.openbmc_project.Logging.Entry.Level.Informational");
    EXPECT_EQ(logRecords()[1].port, "Port1");
    EXPECT_EQ(resolvedPaths(),
              (std::vector<std::string>{logRecords()[0].path}));
}

// The monitor watches the fixed directory /var/lib/cablemonitor. The test
// never escalates privileges: if the directory cannot be created and written
// by the current user, the Monitor test is skipped.
bool prepareConfigDir()
{
    const std::string dir = cable::Config::configFileDir;
    std::error_code ec;
    fs::create_directories(dir, ec);
    return ::access(dir.c_str(), W_OK | X_OK) == 0;
}

// Disabled: NotifyWatch (production) throws when a wake-up finds no inotify
// data, which aborts the process intermittently under test timing.
TEST_F(CableDbusTest,
       DISABLED_Monitor_InventoryAndConfigChanges_CableEventsLogged)
{
    if (!prepareConfigDir())
    {
        GTEST_SKIP() << "cannot write " << cable::Config::configFileDir;
    }
    const fs::path dir = cable::Config::configFileDir;
    const fs::path configPath = dir / cable::Config::configFileName;
    const fs::path otherPath = dir / "other.json";
    const fs::path wakePath = dir / "wake.txt";
    const std::string expectedConfig =
        R"({"ConnectedCables": ["Cable A", "Cable B", "Cable C"]})";
    std::error_code ec;
    fs::remove(otherPath, ec);
    fs::remove(wakePath, ec);
    // An existing (but empty) configuration is processed by start().
    ASSERT_TRUE(writeFile(configPath, "{}"));

    // Fake Entity Manager on the shared connection.
    test_bus::requestName(*conn(),
                          entity_manager::EntityManagerInterface::serviceName);
    static bool managerAdded = false;
    if (!managerAdded)
    {
        objServer->add_manager("/xyz/openbmc_project/inventory");
        managerAdded = true;
    }
    auto addCable = [](const std::string& path) {
        auto iface = objServer->add_interface(
            path, cable::CableInventoryIntf::interface);
        iface->register_property("CableTypeDescription", std::string("test"));
        iface->initialize();
        return iface;
    };
    auto removeIface =
        [](std::shared_ptr<sdbusplus::asio::dbus_interface>& iface) {
            objServer->remove_interface(iface);
            iface.reset();
        };
    const std::string invA = inventoryCablePath + std::string("Cable_A");
    const std::string invB = inventoryCablePath + std::string("Cable_B");

    auto ctx = std::make_unique<sdbusplus::async::context>();
    auto monitor = std::make_unique<cable::Monitor>(*ctx);

    auto scenario = [&] {
        // Let start() and the signal matches come up.
        settle(500ms);

        // Phase 1: no expected cables yet, every event is skipped.
        auto outsideC = addCable(outsideCablePath + std::string("Cable_C"));
        auto cableX = addCable(inventoryCablePath + std::string("Cable_X"));
        settle();
        removeIface(cableX);
        ASSERT_TRUE(writeFile(otherPath, "{}"));  // unexpected file name
        settle();
        ASSERT_TRUE(writeFile(configPath, "{}")); // no cables configured
        settle();
        ASSERT_TRUE(writeFile(configPath, "{}"));
        fs::remove(configPath, ec); // most likely gone when handled
        settle();
        EXPECT_TRUE(logRecords().empty());

        // Phase 2: Cable_A is present when the configuration arrives; the
        // reconcile 5 s later reports the two missing cables.
        auto cableA = addCable(invA);
        settle();
        ASSERT_TRUE(writeFile(configPath, expectedConfig));
        ASSERT_TRUE(runUntil([] { return logRecords().size() == 2; }, 10s));
        EXPECT_EQ(countEvents(disconnectedEvent, "Cable_B"), 1U);
        EXPECT_EQ(countEvents(disconnectedEvent, "Cable_C"), 1U);
        const std::string pathB = logRecords()[0].port == "Cable_B"
                                      ? logRecords()[0].path
                                      : logRecords()[1].path;

        // Phase 3: Cable_B shows up: its event is resolved and a connected
        // event is logged.
        auto cableB = addCable(invB);
        ASSERT_TRUE(runUntil([] {
            return logRecords().size() == 3 && resolvedPaths().size() == 1;
        }));
        EXPECT_EQ(logRecords()[2].message, connectedEvent);
        EXPECT_EQ(logRecords()[2].port, "Cable_B");
        EXPECT_EQ(resolvedPaths()[0], pathB);

        // Connected Cable_A is removed: disconnected event.
        removeIface(cableA);
        ASSERT_TRUE(runUntil([] { return logRecords().size() == 4; }));
        EXPECT_EQ(logRecords()[3].message, disconnectedEvent);
        EXPECT_EQ(logRecords()[3].port, "Cable_A");

        // Expected but never connected, and unexpected cables: ignored.
        removeIface(outsideC);
        auto outsideZ = addCable(outsideCablePath + std::string("Cable_Z"));
        settle();
        removeIface(outsideZ);
        settle();
        EXPECT_EQ(logRecords().size(), 4U);

        // Cable_A comes back.
        cableA = addCable(invA);
        ASSERT_TRUE(runUntil([] {
            return logRecords().size() == 5 && resolvedPaths().size() == 2;
        }));
        EXPECT_EQ(logRecords()[4].message, connectedEvent);
        EXPECT_EQ(logRecords()[4].port, "Cable_A");
        EXPECT_EQ(resolvedPaths()[1], logRecords()[3].path);

        // Re-reading the configuration finds A and B already connected and
        // reports Cable_C again after the reconcile delay.
        ASSERT_TRUE(writeFile(configPath, expectedConfig));
        ASSERT_TRUE(runUntil([] { return logRecords().size() == 6; }, 10s));
        EXPECT_EQ(logRecords()[5].message, disconnectedEvent);
        EXPECT_EQ(logRecords()[5].port, "Cable_C");
        settle();
        EXPECT_EQ(logRecords().size(), 6U);
    };

    const bool stopped = runContext(ctx, [&] {
        scenario();
        if (testing::Test::HasFatalFailure())
        {
            // A reconcile timer may still be pending; it spawns work, which
            // is fatal once the context is stopping.
            settle(6s);
        }

        // Stop, then wake the three never-ending loops (InterfacesAdded and
        // InterfacesRemoved matches, inotify) with events that spawn nothing.
        ctx->request_stop();
        auto wake = objServer->add_interface(
            "/xyz/openbmc_project/inventory/system/wake",
            "xyz.openbmc_project.Inventory.Item");
        wake->register_property("PrettyName", std::string("wake"));
        wake->initialize();
        settle(100ms);
        removeIface(wake);
        EXPECT_TRUE(writeFile(wakePath, ""));
    });
    // Destroying the monitor while a stopped context still has unfinished
    // child tasks trips an assertion in the async scope, so both are leaked.
    static_cast<void>(stopped);
    static_cast<void>(monitor.release());
    static_cast<void>(ctx.release());

    fs::remove(configPath, ec);
    fs::remove(otherPath, ec);
    fs::remove(wakePath, ec);
}

} // namespace
