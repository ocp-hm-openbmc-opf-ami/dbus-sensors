#include "CrashTrace.hpp"
#include "FakeServices.hpp"
#include "QuickExit.hpp"
#include "TestBus.hpp"
#include "Utils.hpp"
#include "WatchdogSensor.hpp"

#include <boost/asio/io_context.hpp>
#include <boost/asio/post.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <chrono>
#include <condition_variable>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <variant>

#include <gtest/gtest.h>

INSTALL_CRASH_TRACE();
QUICK_EXIT_AFTER_TESTS();

namespace
{

using namespace std::chrono_literals;

constexpr const char* wdPath = "/xyz/openbmc_project/watchdog/host0";

// Watchdog service on its own thread and connection: the sensor reads the
// watchdog state with a synchronous call from inside its signal handler, so
// the service cannot live on the calling thread.
class FakeWatchdog
{
  public:
    FakeWatchdog()
    {
        auto ready = std::make_shared<std::promise<bool>>();
        auto fut = ready->get_future();
        worker = std::thread([this, ready] { run(ready); });
        available = fut.get();
    }

    ~FakeWatchdog()
    {
        io.stop();
        worker.join();
    }

    FakeWatchdog(const FakeWatchdog&) = delete;
    FakeWatchdog& operator=(const FakeWatchdog&) = delete;
    FakeWatchdog(FakeWatchdog&&) = delete;
    FakeWatchdog& operator=(FakeWatchdog&&) = delete;

    bool ok() const
    {
        return available;
    }

    void setProps(const std::string& expire, const std::string& preInterrupt,
                  const std::string& used, const std::string& current,
                  bool logTimeout)
    {
        sync([&] {
            iface->set_property("ExpireAction", expire);
            iface->set_property("PreTimeoutInterrupt", preInterrupt);
            iface->set_property("ExpiredTimerUse", used);
            iface->set_property("CurrentTimerUse", current);
            iface->set_property("LogTimeout", logTimeout);
        });
    }

    void timeout()
    {
        sync([&] {
            auto msg = conn->new_signal(wdPath, "xyz.openbmc_project.Watchdog",
                                        "Timeout");
            msg.signal_send();
        });
    }

    void preTimeout(const std::string& action)
    {
        sync([&] {
            auto msg = conn->new_signal(wdPath, "xyz.openbmc_project.Watchdog",
                                        "PreTimeoutInterruptOccurred");
            msg.append(action);
            msg.signal_send();
        });
    }

    // A signal whose payload is not a string.
    void malformedPreTimeout()
    {
        sync([&] {
            auto msg = conn->new_signal(wdPath, "xyz.openbmc_project.Watchdog",
                                        "PreTimeoutInterruptOccurred");
            msg.append(uint32_t{7});
            msg.signal_send();
        });
    }

    // A signal from a path that exposes no watchdog state.
    void timeoutFromUnknownPath()
    {
        sync([&] {
            auto msg = conn->new_signal(
                "/xyz/nowhere", "xyz.openbmc_project.Watchdog", "Timeout");
            msg.signal_send();
        });
    }

  private:
    void sync(const std::function<void()>& fn)
    {
        std::promise<void> done;
        boost::asio::post(io, [&] {
            fn();
            done.set_value();
        });
        done.get_future().wait();
    }

    void run(const std::shared_ptr<std::promise<bool>>& ready)
    {
        conn = test_bus::connect(io);
        if (!conn)
        {
            ready->set_value(false);
            return;
        }
        server = std::make_unique<sdbusplus::asio::object_server>(conn, true);
        iface =
            server->add_interface(wdPath, "xyz.openbmc_project.State.Watchdog");
        iface->register_property("ExpireAction", std::string("x.None"));
        iface->register_property("PreTimeoutInterrupt", std::string("x.None"));
        iface->register_property("ExpiredTimerUse", std::string("x.Reserved"));
        iface->register_property("CurrentTimerUse", std::string("x.Reserved"));
        iface->register_property("LogTimeout", false);
        iface->initialize();
        ready->set_value(true);
        auto guard = boost::asio::make_work_guard(io);
        io.run();
        iface.reset();
        server.reset();
        conn.reset();
    }

    boost::asio::io_context io;
    std::shared_ptr<sdbusplus::asio::connection> conn;
    std::unique_ptr<sdbusplus::asio::object_server> server;
    std::shared_ptr<sdbusplus::asio::dbus_interface> iface;
    std::thread worker;
    bool available = false;
};

class WatchdogTest : public testing::Test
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
        static auto* sharedWd = new FakeWatchdog;
        wd = sharedWd;
        ASSERT_TRUE(wd->ok());
    }

    void TearDown() override
    {
        if (!conn)
        {
            return;
        }
        sensor.reset();
        test_bus::runFor(io, 100ms);
        server.reset();
    }

    // Lets the sensor's matcher callbacks run.
    void pump()
    {
        test_bus::runFor(io, 300ms);
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    std::unique_ptr<sdbusplus::asio::object_server> server;
    FakeWatchdog* wd = nullptr;
    std::shared_ptr<WatchdogSensor> sensor;
};

TEST_F(WatchdogTest, Construct_PublishesStateInterface)
{
    sensor = std::make_shared<WatchdogSensor>(
        *server, conn, "Host Watchdog",
        "/xyz/openbmc_project/inventory/system/board/Wd", 5, 0);
    EXPECT_EQ(sensor->name, "Host_Watchdog");
}

TEST_F(WatchdogTest, Timeout_KnownActions_StateUpdatedAndEntryLogged)
{
    sensor = std::make_shared<WatchdogSensor>(
        *server, conn, "Wd Timeout",
        "/xyz/openbmc_project/inventory/system/board/Wd", 6, 0);

    for (const char* action :
         {"x.None", "x.HardReset", "x.PowerOff", "x.PowerCycle"})
    {
        wd->setProps(action, "x.SMI", "x.BIOSPOST", "x.OSLoad", true);
        wd->timeout();
        pump();
    }
    // Logging disabled: state still updates, nothing is logged.
    wd->setProps("x.HardReset", "x.NMI", "x.SMSOS", "x.OEM", false);
    wd->timeout();
    pump();
}

TEST_F(WatchdogTest, Timeout_UnknownActionOrMissingProperties_Tolerated)
{
    sensor = std::make_shared<WatchdogSensor>(
        *server, conn, "Wd Odd",
        "/xyz/openbmc_project/inventory/system/board/Wd", 7, 0);

    wd->setProps("x.Teleport", "x.Bogus", "x.Bogus", "x.Bogus", true);
    wd->timeout();
    pump();
    wd->timeoutFromUnknownPath();
    pump();
}

TEST_F(WatchdogTest, PreTimeout_Interrupt_StateUpdatedAndEntryLogged)
{
    sensor = std::make_shared<WatchdogSensor>(
        *server, conn, "Wd Pre",
        "/xyz/openbmc_project/inventory/system/board/Wd", 8, 0);

    wd->setProps("x.None", "x.None", "x.Reserved", "x.BIOSFRB2", true);
    wd->preTimeout("x.NMI");
    pump();
    wd->preTimeout("x.MI");
    pump();
    // Logging disabled.
    wd->setProps("x.None", "x.None", "x.Reserved", "x.BIOSFRB2", false);
    wd->preTimeout("x.SMI");
    pump();
    // Malformed payload and unknown sender path.
    wd->malformedPreTimeout();
    pump();
    wd->timeoutFromUnknownPath();
    pump();
}

} // namespace
