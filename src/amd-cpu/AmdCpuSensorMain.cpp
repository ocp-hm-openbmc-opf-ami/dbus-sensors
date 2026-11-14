// Copyright (c) 2026 AMI, A Lattice Company

#include "AmdCpuDeviceReader.hpp"
#include "AmdCpuSensor.hpp"
#include "AmdCpuSensorConfig.hpp"
#include "SensorPaths.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"

#include <boost/asio/error.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/container/flat_map.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus/match.hpp>
#include <sdbusplus/message.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <variant>
#include <vector>

// Entity Manager configuration type that this service owns.
static constexpr const char* sensorType = "amdcpusensor";
static constexpr const char* i3cDevicePath = "/sys/bus/i3c/devices/";
// hwmon powerN_input is microWatts (-> Watts); the sbrmi_i3c tempN_input is
// already whole degrees C.
static constexpr unsigned int powerScaleFactor = 1000000;
// IPMI scales its 8-bit reading over Min..Max, so keep the ranges tight enough
// for small DIMM readings; power1 is the CPU, every other power label a DIMM.
static constexpr const char* cpuPowerLabel = "power1";
static constexpr double maxCpuPowerValue = 500.0;
static constexpr double maxDimmPowerValue = 15.0;
static constexpr double minPowerValue = 0.0;
static constexpr double maxTempValue = 127.0;
static constexpr double minTempValue = -128.0;
// The factors are divisors; a zero would divide every reading by zero.
static_assert(powerScaleFactor != 0 && amd_cpu::sbrmiTempScaleFactor != 0 &&
              amd_cpu::sbtsiTempScaleFactor != 0);

// Keyed by "<configuration path>/<label>", which is unique per sensor, rather
// than by sensor name: two CPUs may legitimately use the same label.
static boost::container::flat_map<std::string, std::shared_ptr<AmdCpuSensor>>
    sensors;

// A hwmon read of an unresponsive SB-RMI/I3C device blocks in an
// uninterruptible kernel sleep, so reads must not run on the main event loop:
// they would freeze D-Bus. Each hwmon device gets one AmdCpuDeviceReader worker
// thread that serializes its reads, so a wedged device stalls only its own
// thread. Boost.Asio's own threading is disabled in this build
// (-DBOOST_ASIO_DISABLE_THREADS), so std::thread is used, not asio thread
// pools. The map persists across rescans (and is intentionally never torn down)
// so a wedged worker can never block reconfiguration or shutdown.
static std::map<std::string, std::shared_ptr<AmdCpuDeviceReader>> deviceReaders;

static std::shared_ptr<AmdCpuDeviceReader> getDeviceReader(
    const std::string& hwmonPath)
{
    auto it = deviceReaders.find(hwmonPath);
    if (it == deviceReaders.end())
    {
        auto result = deviceReaders.emplace(
            hwmonPath, std::make_shared<AmdCpuDeviceReader>());
        it = result.first;
    }
    return it->second;
}

// Resolve "/sys/bus/i3c/devices/<bus>-<addr>/hwmon/hwmonN" from the config's
// Bus and Address. All powerN_input files live under this single hwmon dir.
static std::string findHwmonPath(uint64_t bus, const std::string& address)
{
    std::string addr = address;
    if (addr.starts_with("0x") || addr.starts_with("0X"))
    {
        addr = addr.substr(2);
    }

    std::filesystem::path hwmonRoot =
        std::filesystem::path(i3cDevicePath) /
        (std::to_string(bus) + "-" + addr) / "hwmon";

    std::error_code ec;
    if (!std::filesystem::is_directory(hwmonRoot, ec))
    {
        return {};
    }
    for (const auto& entry : std::filesystem::directory_iterator(hwmonRoot, ec))
    {
        if (entry.is_directory(ec) &&
            entry.path().filename().string().starts_with("hwmon"))
        {
            return entry.path().string();
        }
    }
    return {};
}

// Returns the temperature scale factor for the hwmon device, or nullopt (after
// logging why) when the driver name can't be read or isn't a known one.
static std::optional<unsigned int> getTempScaleFactor(
    const std::string& hwmonPath)
{
    std::optional<std::string> hwmonName = amd_cpu::readHwmonName(hwmonPath);
    if (!hwmonName)
    {
        lg2::error("amdcpusensor: cannot read hwmon name in '{PATH}'", "PATH",
                   hwmonPath);
        return std::nullopt;
    }
    std::optional<unsigned int> factor =
        amd_cpu::tempScaleFactorForDriver(*hwmonName);
    if (!factor)
    {
        lg2::error("amdcpusensor: unknown hwmon driver '{NAME}' in '{PATH}'",
                   "NAME", *hwmonName, "PATH", hwmonPath);
    }
    return factor;
}

static void processSensorConfigs(
    boost::asio::io_context& io, sdbusplus::asio::object_server& objectServer,
    std::shared_ptr<sdbusplus::asio::connection>& dbusConnection,
    const ManagedObjectType& sensorConfigs)
{
    // D-Bus object name -> sensors key, for this scan. Two sensors must never
    // publish the same object path.
    std::map<std::string, std::string> claimedNames;
    // Keys of the sensors this scan produced; everything else in `sensors`
    // belongs to a config or label that has since disappeared.
    std::set<std::string> activeKeys;

    for (const auto& [path, sensorData] : sensorConfigs)
    {
        auto configIt = sensorData.find(configInterfaceName(sensorType));
        if (configIt == sensorData.end())
        {
            continue;
        }
        const SensorBaseConfigMap& config = configIt->second;

        auto busIt = config.find("Bus");
        auto addrIt = config.find("Address");
        auto labelsIt = config.find("Labels");
        if (busIt == config.end() || addrIt == config.end() ||
            labelsIt == config.end())
        {
            lg2::error(
                "amdcpusensor: config at '{PATH}' missing Bus/Address/Labels",
                "PATH", path.str);
            continue;
        }

        std::optional<uint64_t> bus = amd_cpu::getUnsigned(
            busIt->second, std::numeric_limits<uint32_t>::max());
        std::optional<std::string> address =
            amd_cpu::getAddress(addrIt->second);
        if (!bus || !address)
        {
            lg2::error(
                "amdcpusensor: config at '{PATH}' has an invalid Bus/Address",
                "PATH", path.str);
            continue;
        }
        const auto* labels =
            std::get_if<std::vector<std::string>>(&labelsIt->second);
        if (labels == nullptr)
        {
            lg2::error("amdcpusensor: Labels at '{PATH}' is not a string array",
                       "PATH", path.str);
            continue;
        }

        uint8_t lun = defaultLun;
        auto lunIt = config.find("LUN");
        if (lunIt != config.end())
        {
            std::optional<uint64_t> lunValue = amd_cpu::getUnsigned(
                lunIt->second, std::numeric_limits<uint8_t>::max());
            if (!lunValue)
            {
                lg2::error(
                    "amdcpusensor: config at '{PATH}' has an invalid LUN",
                    "PATH", path.str);
                continue;
            }
            lun = static_cast<uint8_t>(*lunValue);
        }

        // CPU/DIMM readings are only valid while the host is on, so that is
        // the default; an explicit PowerState in the config overrides it.
        PowerState readState = PowerState::on;
        auto powerStateIt = config.find("PowerState");
        if (powerStateIt != config.end())
        {
            if (!std::holds_alternative<std::string>(powerStateIt->second))
            {
                lg2::error(
                    "amdcpusensor: config at '{PATH}' has an invalid PowerState",
                    "PATH", path.str);
                continue;
            }
            readState = getPowerState(config);
        }

        std::string hwmonPath = findHwmonPath(*bus, *address);
        if (hwmonPath.empty())
        {
            lg2::error(
                "amdcpusensor: hwmon not found for bus '{BUS}' address '{ADDR}'",
                "BUS", *bus, "ADDR", *address);
            continue;
        }

        // Prefix for labels without an explicit "<label>_Name", so every CPU's
        // "power1"/"temp1" gets a distinct name.
        std::optional<std::string> configName;
        auto configNameIt = config.find("Name");
        if (configNameIt != config.end())
        {
            if (const auto* str =
                    std::get_if<std::string>(&configNameIt->second))
            {
                configName = *str;
            }
        }
        std::string namePrefix =
            amd_cpu::makeNamePrefix(configName, *bus, *address);

        // Only temperature labels depend on the driver's unit, so a failure
        // here must not drop the power sensors of the same device.
        std::optional<unsigned int> tempFactor = getTempScaleFactor(hwmonPath);

        // All of this device's reads share one worker thread so a wedged device
        // ties up only its own thread, never the main loop or other devices.
        std::shared_ptr<AmdCpuDeviceReader> deviceReader =
            getDeviceReader(hwmonPath);

        for (const std::string& label : *labels)
        {
            if (!amd_cpu::isSupportedLabel(label))
            {
                lg2::error(
                    "amdcpusensor: unsupported label '{LABEL}' at '{PATH}'",
                    "LABEL", label, "PATH", path.str);
                continue;
            }
            std::string inputPath = hwmonPath + "/" + label + "_input";
            std::error_code ec;
            if (!std::filesystem::exists(inputPath, ec))
            {
                lg2::error("amdcpusensor: missing attribute '{PATH}'", "PATH",
                           inputPath);
                continue;
            }

            std::string sensorName = amd_cpu::makeSensorName(namePrefix, label);
            auto nameIt = config.find(label + "_Name");
            if (nameIt != config.end())
            {
                const auto* configuredName =
                    std::get_if<std::string>(&nameIt->second);
                if (configuredName == nullptr || configuredName->empty())
                {
                    lg2::error(
                        "amdcpusensor: invalid '{LABEL}_Name' at '{PATH}'",
                        "LABEL", label, "PATH", path.str);
                    continue;
                }
                sensorName = *configuredName;
            }

            uint16_t sensorNumber = defaultSensorNumber;
            auto numIt = config.find(label + "_SensorNumber");
            if (numIt != config.end())
            {
                std::optional<uint64_t> number = amd_cpu::getUnsigned(
                    numIt->second, std::numeric_limits<uint16_t>::max());
                if (!number)
                {
                    lg2::error(
                        "amdcpusensor: invalid '{LABEL}_SensorNumber' at '{PATH}'",
                        "LABEL", label, "PATH", path.str);
                    continue;
                }
                sensorNumber = static_cast<uint16_t>(*number);
            }

            std::vector<thresholds::Threshold> sensorThresholds;
            if (!parseThresholdsFromConfig(sensorData, sensorThresholds,
                                           &label))
            {
                lg2::error("amdcpusensor: error populating thresholds for "
                           "'{NAME}' at '{PATH}'",
                           "NAME", sensorName, "PATH", path.str);
            }

            // isSupportedLabel() only lets "temp<N>" and "power<N>" through,
            // so the prefix selects the unit: "temp" -> degrees C, else Watts.
            bool isTemp = label.starts_with("temp");
            std::string units =
                isTemp ? sensor_paths::unitDegreesC : sensor_paths::unitWatts;
            double maxPowerValue =
                (label == cpuPowerLabel) ? maxCpuPowerValue : maxDimmPowerValue;
            double maxValue = isTemp ? maxTempValue : maxPowerValue;
            double minValue = isTemp ? minTempValue : minPowerValue;
            // The defaults above are per-platform policy; let the config
            // override them per label.
            bool badRange = false;
            for (const auto& [suffix, target] :
                 {std::pair<const char*, double*>{"_MaxValue", &maxValue},
                  std::pair<const char*, double*>{"_MinValue", &minValue}})
            {
                const std::string rangeKey = label + suffix;
                auto rangeIt = config.find(rangeKey);
                if (rangeIt != config.end())
                {
                    std::optional<double> value =
                        amd_cpu::getNumber(rangeIt->second);
                    if (!value)
                    {
                        lg2::error("amdcpusensor: invalid '{KEY}' at '{PATH}'",
                                   "KEY", rangeKey, "PATH", path.str);
                        badRange = true;
                        break;
                    }
                    *target = *value;
                }
            }
            if (badRange || minValue >= maxValue)
            {
                lg2::error(
                    "amdcpusensor: invalid range for '{LABEL}' at '{PATH}'",
                    "LABEL", label, "PATH", path.str);
                continue;
            }
            if (isTemp && !tempFactor)
            {
                lg2::error(
                    "amdcpusensor: skipping '{LABEL}' at '{PATH}', temperature scale unknown",
                    "LABEL", label, "PATH", path.str);
                continue;
            }
            unsigned int factor = isTemp ? *tempFactor : powerScaleFactor;

            std::string key = path.str + "/" + label;
            std::string objectName = escapeName(sensorName);
            if (!amd_cpu::claimName(claimedNames, objectName, key))
            {
                lg2::error(
                    "amdcpusensor: duplicate sensor name '{NAME}' at '{PATH}', skipping",
                    "NAME", sensorName, "PATH", path.str);
                continue;
            }
            // Drop a leftover sensor from an earlier scan that still holds
            // this D-Bus name under a different key (e.g. after a rename).
            for (auto it = sensors.begin(); it != sensors.end();)
            {
                if (it->first != key && it->second &&
                    it->second->name == objectName)
                {
                    it = sensors.erase(it);
                }
                else
                {
                    ++it;
                }
            }

            activeKeys.insert(key);
            auto& sensor = sensors[key];
            // Replace any existing instance so a re-read picks up config edits.
            sensor = nullptr;
            sensor = std::make_shared<AmdCpuSensor>(
                inputPath, sensorType, objectServer, dbusConnection, io,
                sensorName, std::move(sensorThresholds), path.str, units,
                maxValue, minValue, factor, sensorNumber, lun, readState,
                deviceReader);
            sensor->setupRead();
        }
    }

    for (auto it = sensors.begin(); it != sensors.end();)
    {
        if (activeKeys.contains(it->first))
        {
            ++it;
        }
        else
        {
            it = sensors.erase(it);
        }
    }
}

// Asynchronous so the daemon keeps servicing D-Bus and timers while Entity
// Manager is busy; the scan runs from the callback once the reply arrives.
static void createSensors(
    boost::asio::io_context& io, sdbusplus::asio::object_server& objectServer,
    std::shared_ptr<sdbusplus::asio::connection>& dbusConnection)
{
    auto getter = std::make_shared<GetSensorConfiguration>(
        dbusConnection, [&io, &objectServer, &dbusConnection](
                            const ManagedObjectType& sensorConfigs) {
            processSensorConfigs(io, objectServer, dbusConnection,
                                 sensorConfigs);
        });
    getter->getConfiguration(std::vector<std::string>{sensorType});
}

// Entity Manager removed a configuration interface: drop its sensors so they
// do not stay on D-Bus.
static void interfaceRemoved(sdbusplus::message_t& message)
{
    sdbusplus::message::object_path path;
    std::vector<std::string> interfaces;
    message.read(path, interfaces);

    for (auto it = sensors.begin(); it != sensors.end();)
    {
        if (it->second && it->second->configurationPath == path &&
            std::ranges::find(interfaces, it->second->configInterface) !=
                interfaces.end())
        {
            it = sensors.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

int main()
{
    boost::asio::io_context io;
    auto systemBus = std::make_shared<sdbusplus::asio::connection>(io);
    systemBus->request_name("xyz.openbmc_project.AmdCpuSensor");
    sdbusplus::asio::object_server objectServer(systemBus, true);
    objectServer.add_manager("/xyz/openbmc_project/sensors");

    // Sensors gated on host power call isPowerOn(), which throws if the power
    // match does not exist yet, so create it before any sensor is built.
    // The I3C hwmon devices usually only appear once the host is on, so rescan
    // on power-on. Power-off needs no action: each sensor's read loop already
    // reports itself unavailable while readingStateGood() is false.
    setupPowerMatchCallback(systemBus, [&](PowerState, bool powerOn) {
        if (powerOn)
        {
            createSensors(io, objectServer, systemBus);
        }
    });
    // Without this, thresholds can never be set in manufacturing mode.
    setupManufacturingModeMatch(*systemBus);

    boost::asio::post(io,
                      [&]() { createSensors(io, objectServer, systemBus); });

    boost::asio::steady_timer configTimer(io);
    std::function<void(sdbusplus::message_t&)> eventHandler =
        [&](sdbusplus::message_t&) {
            configTimer.expires_after(std::chrono::seconds(1));
            configTimer.async_wait([&](const boost::system::error_code& ec) {
                if (ec == boost::asio::error::operation_aborted)
                {
                    return;
                }
                createSensors(io, objectServer, systemBus);
            });
        };

    auto match = std::make_unique<sdbusplus::bus::match_t>(
        static_cast<sdbusplus::bus_t&>(*systemBus),
        "type='signal',member='PropertiesChanged',path_namespace='/xyz/"
        "openbmc_project/inventory',arg0namespace='" +
            configInterfaceName(sensorType) + "'",
        eventHandler);

    auto ifaceRemovedMatch = std::make_unique<sdbusplus::bus::match_t>(
        static_cast<sdbusplus::bus_t&>(*systemBus),
        "type='signal',member='InterfacesRemoved',arg0path='" +
            std::string(inventoryPath) + "/'",
        [](sdbusplus::message_t& msg) { interfaceRemoved(msg); });

    io.run();
    return 0;
}
