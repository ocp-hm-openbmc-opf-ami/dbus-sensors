#pragma once

#include "TestBus.hpp"
#include "Utils.hpp"

#include <boost/asio/io_context.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <memory>
#include <string>

// Test-only fake host state service on the shared connection. Sensors that
// read "only while the host is on" (PowerState::on) need it: the power match
// reads CurrentHostState once, and later changes are signalled immediately
// when the host goes off (turning it on again is delayed by ten seconds).
namespace fake_host
{

constexpr const char* running =
    "xyz.openbmc_project.State.Host.HostState.Running";
constexpr const char* off = "xyz.openbmc_project.State.Host.HostState.Off";

inline std::shared_ptr<sdbusplus::asio::dbus_interface>& iface()
{
    // Intentionally leaked: the match and server live for the whole process.
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
    static auto* holder = new std::shared_ptr<sdbusplus::asio::dbus_interface>;
    return *holder;
}

inline void ensureRunning(
    const std::shared_ptr<sdbusplus::asio::connection>& conn,
    boost::asio::io_context& io)
{
    static bool done = false;
    if (done)
    {
        return;
    }
    done = true;
    test_bus::requestName(*conn, "xyz.openbmc_project.State.Host0");
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
    auto* server = new sdbusplus::asio::object_server(conn, true);
    iface() = server->add_interface("/xyz/openbmc_project/state/host0",
                                    "xyz.openbmc_project.State.Host");
    iface()->register_property("CurrentHostState", std::string(running));
    iface()->initialize();
    setupPowerMatch(conn);
    test_bus::runUntil(io, [] { return isPowerOn(); });
}

inline void powerOff(boost::asio::io_context& io)
{
    iface()->set_property("CurrentHostState", std::string(off));
    test_bus::runUntil(io, [] { return !isPowerOn(); });
}

} // namespace fake_host
