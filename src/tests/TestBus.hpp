#pragma once

#include <boost/asio/io_context.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/bus.hpp>
#include <sdbusplus/exception.hpp>

#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <exception>
#include <functional>
#include <memory>
#include <string_view>

// Test-only helpers for tests that need a D-Bus connection.
//
// The unit-test container (dbus-unit-test.py) starts a private session bus
// with an allow-all policy and exports DBUS_STARTER_BUS_TYPE=session, so
// sd_bus_open() connects to an isolated bus. Tests must call GTEST_SKIP()
// when connect() returns nullptr (for example when run outside the
// container).
namespace test_bus
{

// Opens a fresh, independent connection to the private session bus (never
// the thread-default bus) so each test owns its well-known names and
// matches. Returns nullptr unless the private session bus environment set up
// by dbus-unit-test.py is present, so tests never publish fake services on a
// real system bus.
inline std::shared_ptr<sdbusplus::asio::connection> connect(
    boost::asio::io_context& io)
{
    const char* busType = std::getenv("DBUS_STARTER_BUS_TYPE");
    if (busType == nullptr || std::string_view(busType) != "session" ||
        std::getenv("DBUS_SESSION_BUS_ADDRESS") == nullptr)
    {
        return nullptr;
    }
    try
    {
        return std::make_shared<sdbusplus::asio::connection>(
            io, sdbusplus::bus::new_user());
    }
    catch (const std::exception&)
    {
        return nullptr;
    }
}

// One io_context per test binary. With BOOST_ASIO_HAS_IO_URING every
// io_context owns an io_uring instance, and creating one per test exhausts
// the kernel's io_uring memory in the parallel test run (ENOMEM). It is
// intentionally leaked so that function-static objects in production code
// that bind to it stay valid until process exit.
inline boost::asio::io_context& sharedIo()
{
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
    static auto* io = new boost::asio::io_context;
    return *io;
}

// One connection per test binary on sharedIo(), or nullptr when the private
// session bus is unavailable. Never destroyed: sdbusplus::asio::connection
// posts handlers that capture `this`, so destroying it while the shared
// io_context lives on could leave dangling handlers.
inline std::shared_ptr<sdbusplus::asio::connection> sharedConnection()
{
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
    static auto* conn =
        new std::shared_ptr<sdbusplus::asio::connection>(connect(sharedIo()));
    return *conn;
}

// Claims a well-known name on the shared connection. Repeated requests from
// the same connection fail with EALREADY, which is treated as success.
inline void requestName(sdbusplus::asio::connection& conn, const char* name)
{
    try
    {
        conn.request_name(name);
    }
    catch (const sdbusplus::exception::SdBusError& e)
    {
        if (e.get_errno() != EALREADY)
        {
            throw;
        }
    }
}

// Runs the io_context until the predicate holds or the timeout expires.
inline bool runUntil(
    boost::asio::io_context& io, const std::function<bool()>& predicate,
    std::chrono::milliseconds timeout = std::chrono::seconds(5))
{
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!predicate())
    {
        if (std::chrono::steady_clock::now() >= deadline)
        {
            return false;
        }
        io.restart();
        io.run_for(std::chrono::milliseconds(10));
    }
    return true;
}

// Runs the io_context for a fixed duration, processing all pending work.
inline void runFor(boost::asio::io_context& io,
                   std::chrono::milliseconds duration)
{
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline)
    {
        io.restart();
        io.run_for(std::chrono::milliseconds(10));
    }
}

} // namespace test_bus
