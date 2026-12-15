#pragma once

#include "TestBus.hpp"
#include "Utils.hpp"

#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <map>
#include <memory>
#include <string>
#include <variant>
#include <vector>

// Test-only fake ObjectMapper and Entity Manager configuration objects, all
// served by the shared test connection. Daemons discover their configuration
// with GetSensorConfiguration, which asks the mapper for GetSubTree and then
// calls GetAll on the owner of every returned interface.
namespace fake_config
{

// Configuration objects the fake mapper currently reports: path -> interfaces.
inline std::map<std::string, std::vector<std::string>>& mapperTree()
{
    // Intentionally leaked: the mapper handler outlives every test.
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
    static auto* tree = new std::map<std::string, std::vector<std::string>>;
    return *tree;
}

// Registers the fake mapper once per process and claims the mapper and
// Entity Manager names on the shared connection.
// Tests that host Entity Manager on another thread pass claimEntityManager =
// false, so the shared connection does not own that name.
inline void ensureMapper(
    const std::shared_ptr<sdbusplus::asio::connection>& conn,
    bool claimEntityManager = true)
{
    static bool registered = false;
    if (registered)
    {
        return;
    }
    registered = true;
    test_bus::requestName(*conn, mapper::busName);
    if (claimEntityManager)
    {
        test_bus::requestName(*conn, entityManagerName);
    }
    // NOLINTBEGIN(cppcoreguidelines-owning-memory)
    auto* mapperServer = new sdbusplus::asio::object_server(conn, true);
    static auto mapperIface =
        mapperServer->add_interface(mapper::path, mapper::interface);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    mapperIface->register_method(
        mapper::subtree,
        [conn](const std::string&, int32_t,
               const std::vector<std::string>&) -> GetSubTreeType {
            GetSubTreeType result;
            const std::string owner = conn->get_unique_name();
            for (const auto& [path, ifaces] : mapperTree())
            {
                result.push_back({path, {{owner, ifaces}}});
            }
            return result;
        });
    mapperIface->initialize();
}

// Owns the D-Bus interfaces of fake configuration objects for one test.
class Objects
{
  public:
    explicit Objects(sdbusplus::asio::object_server& server) : server(server) {}
    ~Objects()
    {
        clear();
    }

    Objects(const Objects&) = delete;
    Objects(Objects&&) = delete;
    Objects& operator=(const Objects&) = delete;
    Objects& operator=(Objects&&) = delete;

    void add(const std::string& path, const std::string& iface,
             const SensorBaseConfigMap& props)
    {
        auto dbusIface = server.add_interface(path, iface);
        for (const auto& [key, value] : props)
        {
            std::visit(
                [&](const auto& v) { dbusIface->register_property(key, v); },
                value);
        }
        dbusIface->initialize();
        ifaces.push_back(dbusIface);
        mapperTree()[path].push_back(iface);
    }

    void clear()
    {
        for (const auto& iface : ifaces)
        {
            server.remove_interface(iface);
        }
        ifaces.clear();
        mapperTree().clear();
    }

  private:
    sdbusplus::asio::object_server& server;
    std::vector<std::shared_ptr<sdbusplus::asio::dbus_interface>> ifaces;
};

} // namespace fake_config
