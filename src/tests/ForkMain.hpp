#pragma once

#include "TestBus.hpp"
#include "Utils.hpp"

#include <signal.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <unistd.h>

#include <boost/asio/io_context.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/bus/match.hpp>

#include <chrono>
#include <cstdio>
#include <map>
#include <string>
#include <thread>
#include <variant>
#include <vector>

// Runs a daemon's main() in a forked child so that its start-up code, which
// builds its own io_context and bus connection and then blocks in io.run(),
// can be covered. The child connects to the same private session bus as the
// test, is stopped by a timer after `life`, flushes its coverage data and
// exits. The parent keeps pumping its own io_context meanwhile so the fake
// services hosted there keep answering, and may call `poke` to inject bus
// traffic while the child runs.

// Provided by libgcov only in coverage builds.
extern "C" void __gcov_dump(void) __attribute__((weak));

namespace fork_main
{

// CPU presence changes under the CPU inventory path: present, absent, an
// unparsable name and one without a Present property.
inline void pokeCpuPresence()
{
    auto conn = test_bus::sharedConnection();
    if (!conn)
    {
        return;
    }
    const std::string base = std::string(cpuInventoryPath);
    auto send = [&](const std::string& leaf, const std::string& prop,
                    bool value) {
        auto msg = conn->new_signal((base + leaf).c_str(),
                                    "org.freedesktop.DBus.Properties",
                                    "PropertiesChanged");
        msg.append(std::string("xyz.openbmc_project.Inventory.Item"),
                   std::map<std::string, std::variant<bool>>{{prop, value}},
                   std::vector<std::string>{});
        msg.signal_send();
    };
    send("/cpu1", "Present", true);
    send("/cpuX", "Present", true);
    send("/cpu2", "Present", false);
    send("/cpu3", "Other", true);
}

// Sends the signals a daemon's configuration watchers react to: a
// PropertiesChanged for its configuration interface (which arms the rescan
// timer) and an InterfacesRemoved for the same configuration object.
inline void pokeConfig(const std::string& type)
{
    auto conn = test_bus::sharedConnection();
    if (!conn)
    {
        return;
    }
    const std::string iface = configInterfaceName(type);
    const std::string path =
        "/xyz/openbmc_project/inventory/system/board/PokeTarget";
    auto changed = conn->new_signal(
        path.c_str(), "org.freedesktop.DBus.Properties", "PropertiesChanged");
    changed.append(iface, std::map<std::string, std::variant<double>>{},
                   std::vector<std::string>{});
    changed.signal_send();
    auto removed = conn->new_signal("/xyz/openbmc_project/inventory",
                                    "org.freedesktop.DBus.ObjectManager",
                                    "InterfacesRemoved");
    removed.append(sdbusplus::message::object_path(path),
                   std::vector<std::string>{iface});
    removed.signal_send();
}

inline void onAlarm(int /*sig*/)
{
    std::fprintf(stderr, "fork_main: child stopped by timer (gcov %d)\n",
                 __gcov_dump != nullptr);
    if (__gcov_dump != nullptr)
    {
        __gcov_dump();
    }
    _exit(0);
}

inline int callMain(int (*fn)())
{
    return fn();
}

inline int callMain(int (*fn)(int, char**))
{
    char name[] = "daemon";
    char* argv[] = {name, nullptr};
    return fn(1, argv);
}

template <typename Main, typename Poke>
bool run(boost::asio::io_context& io, Main mainFn,
         std::chrono::milliseconds life, Poke&& poke)
{
    using namespace std::chrono_literals;
    const pid_t pid = fork();
    if (pid < 0)
    {
        return false;
    }
    if (pid == 0)
    {
        struct sigaction sa{};
        sa.sa_handler = onAlarm;
        sigemptyset(&sa.sa_mask);
        sigaction(SIGALRM, &sa, nullptr);
        struct itimerval timer{};
        timer.it_value.tv_sec = life.count() / 1000;
        timer.it_value.tv_usec = (life.count() % 1000) * 1000;
        setitimer(ITIMER_REAL, &timer, nullptr);
        const int rc = callMain(mainFn);
        std::fprintf(stderr, "fork_main: child main returned %d\n", rc);
        if (__gcov_dump != nullptr)
        {
            __gcov_dump();
        }
        _exit(rc);
    }

    const auto start = std::chrono::steady_clock::now();
    bool poked = false;
    while (true)
    {
        test_bus::runFor(io, 20ms);
        int status = 0;
        if (waitpid(pid, &status, WNOHANG) == pid)
        {
            return WIFEXITED(status) && WEXITSTATUS(status) == 0;
        }
        const auto elapsed = std::chrono::steady_clock::now() - start;
        if (!poked && elapsed > life / 2)
        {
            poked = true;
            poke();
        }
        if (elapsed > life + 10s)
        {
            kill(pid, SIGKILL);
            waitpid(pid, &status, 0);
            return false;
        }
    }
}

} // namespace fork_main
