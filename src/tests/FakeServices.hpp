#pragma once

#include "TestBus.hpp"
#include "Utils.hpp"

#include <boost/asio/executor_work_guard.hpp>
#include <boost/asio/io_context.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <algorithm>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <variant>
#include <vector>

// Test-only fake Entity Manager and logging service on their own connection
// and thread. Production code that calls these services synchronously (a
// blocking sd_bus_call) cannot be served from the calling thread, so the
// fakes must live elsewhere.
namespace fake_services
{

struct Object
{
    std::string path;
    std::string iface;
    SensorBaseConfigMap props;
};

class Services
{
  public:
    // With hostMapper the thread also serves xyz.openbmc_project.ObjectMapper
    // GetSubTree for the configured objects (exact interface match, path
    // below the requested root), as needed by code that resolves objects
    // with synchronous mapper calls.
    explicit Services(std::vector<Object> objects = {},
                      bool hostMapper = false) :
        objects(std::move(objects)), hostMapper(hostMapper)
    {
        auto readyFuture = ready.get_future();
        worker = std::thread([this] { run(); });
        available = readyFuture.get();
    }

    ~Services()
    {
        fakeIo.stop();
        worker.join();
    }

    Services(const Services&) = delete;
    Services(Services&&) = delete;
    Services& operator=(const Services&) = delete;
    Services& operator=(Services&&) = delete;

    bool ok() const
    {
        return available;
    }

    // Messages passed to xyz.openbmc_project.Logging.Create so far.
    std::vector<std::string> logMessages() const
    {
        std::lock_guard<std::mutex> lock(mutex);
        return messages;
    }

  private:
    void run()
    {
        auto fakeConn = test_bus::connect(fakeIo);
        if (!fakeConn)
        {
            ready.set_value(false);
            return;
        }
        test_bus::requestName(*fakeConn, entityManagerName);
        test_bus::requestName(*fakeConn, "xyz.openbmc_project.Logging");
        sdbusplus::asio::object_server server(fakeConn, true);
        server.add_manager("/xyz/openbmc_project/inventory");

        std::vector<std::shared_ptr<sdbusplus::asio::dbus_interface>> ifaces;
        for (const auto& object : objects)
        {
            auto iface = server.add_interface(object.path, object.iface);
            for (const auto& [key, value] : object.props)
            {
                std::visit(
                    [&](const auto& v) { iface->register_property(key, v); },
                    value);
            }
            iface->initialize();
            ifaces.push_back(iface);
        }

        auto logging =
            server.add_interface("/xyz/openbmc_project/logging",
                                 "xyz.openbmc_project.Logging.Create");
        logging->register_method(
            "Create", [this](const std::string& message, const std::string&,
                             const std::map<std::string, std::string>&) {
                std::lock_guard<std::mutex> lock(mutex);
                messages.push_back(message);
            });
        logging->initialize();

        std::shared_ptr<sdbusplus::asio::dbus_interface> mapperIface;
        if (hostMapper)
        {
            test_bus::requestName(*fakeConn, mapper::busName);
            mapperIface = server.add_interface(mapper::path, mapper::interface);
            mapperIface->register_method(
                mapper::subtree,
                [this](
                    const std::string& root, int32_t,
                    const std::vector<std::string>& wanted) -> GetSubTreeType {
                    GetSubTreeType result;
                    for (const auto& object : this->objects)
                    {
                        if (!object.path.starts_with(root) ||
                            std::find(wanted.begin(), wanted.end(),
                                      object.iface) == wanted.end())
                        {
                            continue;
                        }
                        result.push_back(
                            {object.path,
                             {{entityManagerName, {object.iface}}}});
                    }
                    return result;
                });
            mapperIface->initialize();
        }

        ready.set_value(true);
        auto guard = boost::asio::make_work_guard(fakeIo);
        fakeIo.run();
    }

    std::vector<Object> objects;
    bool hostMapper;
    boost::asio::io_context fakeIo;
    std::promise<bool> ready;
    std::thread worker;
    bool available = false;
    mutable std::mutex mutex;
    std::vector<std::string> messages;
};

} // namespace fake_services
