#include "CrashTrace.hpp"
#include "FakeGpiod.hpp"
#include "ForkMain.hpp"
#include "QuickExit.hpp"
#include "SystemdInterface.hpp"
#include "TestBus.hpp"

#include <boost/asio/io_context.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/async.hpp>
#include <sdbusplus/async/timer.hpp>

#include <atomic>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#define main leakDetectorMain
#include "../leakdetector/LeakDetectionManager.cpp"
#undef main
#pragma GCC diagnostic pop

INSTALL_CRASH_TRACE();
QUICK_EXIT_AFTER_TESTS();

namespace
{

using namespace std::chrono_literals;

constexpr const char* entryIface = "xyz.openbmc_project.Logging.Entry";

struct LogRecord
{
    std::string message;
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

std::vector<std::string>& startedUnits()
{
    static std::vector<std::string> units;
    return units;
}

class LeakTest : public testing::Test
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
        objServer->add_manager("/xyz/openbmc_project/inventory");

        // Fake phosphor-logging.
        test_bus::requestName(*conn(), "xyz.openbmc_project.Logging");
        auto create =
            objServer->add_interface("/xyz/openbmc_project/logging",
                                     "xyz.openbmc_project.Logging.Create");
        create->register_method(
            "Create",
            [](const std::string& message, const std::string&,
               const std::map<std::string, std::string>&)
                -> sdbusplus::message::object_path {
                static size_t entryId = 0;
                const std::string path = "/xyz/openbmc_project/logging/entry/" +
                                         std::to_string(++entryId);
                logRecords().push_back({message, path});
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

        // Fake systemd manager.
        test_bus::requestName(*conn(), "org.freedesktop.systemd1");
        auto manager = objServer->add_interface(
            "/org/freedesktop/systemd1", "org.freedesktop.systemd1.Manager");
        manager->register_method(
            "StartUnit",
            [](const std::string& unit,
               const std::string&) -> sdbusplus::message::object_path {
                startedUnits().push_back(unit);
                if (unit.starts_with("fail"))
                {
                    throw std::runtime_error("unit refused");
                }
                return sdbusplus::message::object_path(
                    "/org/freedesktop/systemd1/job/1");
            });
        manager->initialize();

        // Fake Entity Manager name (objects are added per test).
        test_bus::requestName(
            *conn(), entity_manager::EntityManagerInterface::serviceName);
    }

    void SetUp() override
    {
        if (!conn())
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        logRecords().clear();
        resolvedPaths().clear();
        startedUnits().clear();
    }

    static std::shared_ptr<sdbusplus::asio::connection> conn()
    {
        return test_bus::sharedConnection();
    }

    static boost::asio::io_context& io()
    {
        return test_bus::sharedIo();
    }

    // Runs ctx on a worker thread while this thread serves the fakes.
    static bool runContext(
        std::unique_ptr<sdbusplus::async::context>& ctx,
        const std::function<void()>& driver = [] {})
    {
        auto finished = std::make_shared<std::atomic<bool>>(false);
        std::thread runner([context = ctx.get(), finished] {
            context->run();
            *finished = true;
        });
        driver();
        if (!test_bus::runUntil(
                io(), [&finished] { return finished->load(); }, 15s))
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

sdbusplus::asio::object_server* LeakTest::objServer = nullptr;

auto eventSequence(sdbusplus::async::context& ctx, leak::Events& events)
    -> sdbusplus::async::task<>
{
    const sdbusplus::message::object_path det("/xyz/detector/Cable1");
    using State = leak::DetectorStateIntf::DetectorState;
    using Level = leak::config::DetectorLevel;
    // Normal without a pending event does nothing.
    co_await events.generateLeakEvent(det, State::Normal, Level::warning);
    co_await events.generateLeakEvent(det, State::Abnormal, Level::warning);
    co_await events.generateLeakEvent(det, State::Abnormal, Level::critical);
    // Each pending event is resolved and a normal event committed.
    co_await events.generateLeakEvent(det, State::Normal, Level::warning);
    co_await events.generateLeakEvent(det, State::Normal, Level::critical);
    ctx.request_stop();
}

TEST_F(LeakTest, Events_AssertAndDeassert_CommitAndResolve)
{
    auto ctx = std::make_unique<sdbusplus::async::context>();
    auto events = std::make_unique<leak::Events>(*ctx);
    ctx->spawn(eventSequence(*ctx, *events));
    if (!runContext(ctx))
    {
        static_cast<void>(events.release());
        return;
    }
    // warning + critical asserted, then two normal events.
    EXPECT_EQ(logRecords().size(), 4U);
    EXPECT_EQ(resolvedPaths().size(), 2U);
}

// Stops the context once the fakes have had time to serve the manager.
auto stopAfter(sdbusplus::async::context& ctx, std::chrono::seconds delay)
    -> sdbusplus::async::task<>
{
    co_await sdbusplus::async::sleep_for(ctx, delay);
    ctx.request_stop();
}

auto startUnits(sdbusplus::async::context& ctx) -> sdbusplus::async::task<>
{
    co_await systemd::SystemdInterface::startUnit(ctx, "");
    co_await systemd::SystemdInterface::startUnit(ctx, "good.service");
    co_await systemd::SystemdInterface::startUnit(ctx, "fail.service");
    ctx.request_stop();
}

TEST_F(LeakTest, Systemd_StartUnit_EmptySuccessAndFailure)
{
    auto ctx = std::make_unique<sdbusplus::async::context>();
    ctx->spawn(startUnits(*ctx));
    ASSERT_TRUE(runContext(ctx));
    EXPECT_EQ(startedUnits(),
              (std::vector<std::string>{"good.service", "fail.service"}));
}

TEST_F(LeakTest, DetectionManager_Configurations_ValidAndInvalidHandled)
{
    const std::string base = "/xyz/openbmc_project/inventory/system/board/B/";
    auto addConfig = [&](const std::string& name, const std::string& type,
                         const std::string& polarity, const std::string& level,
                         const std::string& pin = "NO_SUCH_PIN") {
        auto iface = objServer->add_interface(
            base + name, leak::GPIODetectorConfigIntf::interface);
        iface->register_property("Name", name);
        iface->register_property("Type", type);
        iface->register_property("PinName", pin);
        iface->register_property("Polarity", polarity);
        iface->register_property("Level", level);
        iface->initialize();
        return iface;
    };
    // The pin does not exist, so creating the detector fails and is logged.
    fake_gpiod::clear();
    fake_gpiod::add("LEAK_PIN_A", 0);
    fake_gpiod::add("LEAK_PIN_B", 0);
    fake_gpiod::add("LEAK_PIN_C", 0).failRequest = true;
    auto ok =
        addConfig("Leak1", "LeakSensingCable", "High", "Warning", "LEAK_PIN_A");
    auto critical =
        addConfig("Leak5", "LeakSensingCable", "Low", "Critical", "LEAK_PIN_B");
    auto refused =
        addConfig("Leak6", "Unknown", "High", "Warning", "LEAK_PIN_C");
    auto badPolarity =
        addConfig("Leak2", "LeakSensingCable", "Sideways", "Warning");
    auto badLevel = addConfig("Leak3", "Unknown", "High", "Apocalyptic");
    auto okCritical = addConfig("Leak4", "Unknown", "High", "Critical");

    auto ctx = std::make_unique<sdbusplus::async::context>();
    auto manager = std::make_unique<leak::DetectionManager>(*ctx);
    ctx->spawn(stopAfter(*ctx, 9s));
    auto driver = [&] {
        test_bus::runFor(io(), 1500ms);
        // Warning detector: pin asserted, then released again.
        fake_gpiod::set("LEAK_PIN_A", 1);
        test_bus::runFor(io(), 1500ms);
        fake_gpiod::set("LEAK_PIN_A", 0);
        test_bus::runFor(io(), 1000ms);
        // Critical detector (active low): pin driven low asserts it.
        fake_gpiod::set("LEAK_PIN_B", 1);
        test_bus::runFor(io(), 1000ms);
        fake_gpiod::set("LEAK_PIN_B", 0);
        test_bus::runFor(io(), 1500ms);
        // Removing a configuration drops its detector.
        objServer->remove_interface(ok);
        test_bus::runFor(io(), 3000ms);
        // The context stops after its timer; wake the never-ending
        // InterfacesAdded/Removed match loops with events that spawn nothing.
        test_bus::runFor(io(), 3000ms);
        auto wake = objServer->add_interface(
            "/xyz/openbmc_project/inventory/system/wake",
            "xyz.openbmc_project.Inventory.Item");
        wake->register_property("PrettyName", std::string("wake"));
        wake->initialize();
        // The GPIO event loops need an event of their own to notice the stop.
        fake_gpiod::set("LEAK_PIN_B", 1);
        fake_gpiod::set("LEAK_PIN_A", 1);
        test_bus::runFor(io(), 400ms);
        objServer->remove_interface(wake);
    };
    if (!runContext(ctx, driver))
    {
        static_cast<void>(manager.release());
        return;
    }
    objServer->remove_interface(critical);
    objServer->remove_interface(refused);
    objServer->remove_interface(badPolarity);
    objServer->remove_interface(badLevel);
    objServer->remove_interface(okCritical);
}

TEST_F(LeakTest, Main_RunsInChild_StartsAndStops)
{
    fork_main::run(io(), leakDetectorMain, 2500ms, [] {});
    SUCCEED();
}

} // namespace
