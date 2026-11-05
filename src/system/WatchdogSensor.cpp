#include <unistd.h>

#include <WatchdogSensor.hpp>
#include <boost/asio/read_until.hpp>
#include <boost/date_time/posix_time/posix_time.hpp>
#include <phosphor-logging/lg2.hpp>

#include <fstream>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace
{
using WatchdogProperties =
    boost::container::flat_map<std::string,
                               std::variant<std::string, uint64_t, bool>>;

// Strips the D-Bus enum prefix off `value` and maps it through `table`.
template <typename Map, typename Enum>
uint8_t lookupNibble(std::string_view value, const Map& table, Enum fallback)
{
    value.remove_prefix(std::min(value.find_last_of(".") + 1, value.size()));

    std::string name{value};
    auto found = table.find(name.c_str());
    return found != table.end() ? static_cast<uint8_t>(found->second)
                                : static_cast<uint8_t>(fallback);
}

template <typename Map, typename Enum>
uint8_t lookupNibble(const WatchdogProperties& props, const char* property,
                     const Map& table, Enum fallback)
{
    auto prop = props.find(property);
    if (prop == props.end())
    {
        return static_cast<uint8_t>(fallback);
    }

    const auto* value = std::get_if<std::string>(&prop->second);
    if (value == nullptr)
    {
        return static_cast<uint8_t>(fallback);
    }

    return lookupNibble(*value, table, fallback);
}

std::optional<WatchdogProperties> getWatchdogStatus(
    const std::shared_ptr<sdbusplus::asio::connection>& conn,
    sdbusplus::message::message& msg)
{
    sdbusplus::message::message request =
        conn->new_method_call(msg.get_sender(), msg.get_path(),
                              "org.freedesktop.DBus.Properties", "GetAll");
    request.append("xyz.openbmc_project.State.Watchdog");

    WatchdogProperties status;
    try
    {
        sdbusplus::message::message response = conn->call(request);
        response.read(status);
    }
    catch (const sdbusplus::exception_t& e)
    {
        lg2::error("Error getting watchdog status from '{PATH}': {ERR}", "PATH",
                   msg.get_path(), "ERR", e.what());
        return std::nullopt;
    }

    return status;
}
} // namespace

WatchdogSensor::WatchdogSensor(
    sdbusplus::asio::object_server& objectServer,
    std::shared_ptr<sdbusplus::asio::connection>& conn,
    /*boost::asio::io_service& io,*/
    const std::string& sensorName, const std::string& sensorConfiguration,
    uint16_t sensorNumber, uint8_t lun) :
    Discrete(escapeName(sensorName), sensorConfiguration, conn, sensorNumber,
             lun),
    objServer(objectServer)
{
    sensorInterface = objectServer.add_interface(
        "/xyz/openbmc_project/sensors/watchdog/" + name,
        "xyz.openbmc_project.Sensor.State");

    association = objectServer.add_interface(
        "/xyz/openbmc_project/sensors/watchdog/" + name,
        association::interface);
    setInitialProperties();

    const std::string objPath = "/xyz/openbmc_project/sensors/watchdog/" + name;
    auto watchdogEventMatcherCallback =
        [this, conn, objPath](sdbusplus::message::message& msg) mutable {
            // SEL event data is three bytes where 0xFF means unspecified
            std::vector<uint8_t> eventData(selEvtDataMaxSize, 0xFF);
            std::vector<std::string> logData;

            auto watchdogStatus = getWatchdogStatus(conn, msg);
            if (!watchdogStatus)
            {
                return;
            }

            auto getExpireAction = watchdogStatus->find("ExpireAction");
            if (getExpireAction == watchdogStatus->end())
            {
                return;
            }

            const auto* expireActionStr =
                std::get_if<std::string>(&getExpireAction->second);
            if (expireActionStr == nullptr)
            {
                return;
            }

            std::string_view expireAction = *expireActionStr;
            expireAction.remove_prefix(std::min(
                expireAction.find_last_of(".") + 1, expireAction.size()));

            std::string action{expireAction};
            auto findEvent = eventType.find(action.c_str());
            if (findEvent != eventType.end())
            {
                const auto offset = static_cast<uint8_t>(findEvent->second);
                updateState(sensorInterface,
                            static_cast<uint16_t>(1U << offset));
                eventData[0] = offset;
            }
            else
            {
                lg2::warning("Unknown watchdog ExpireAction '{ACTION}', "
                             "logging SEL with unspecified event offset",
                             "ACTION", action);
            }

            // the pre-timeout interrupt type and the timer use in
            // effect at expiration are both reported in Event Data 2.
            eventData[1] = static_cast<uint8_t>(
                (lookupNibble(*watchdogStatus, "PreTimeoutInterrupt",
                              interruptType,
                              watchdogInterruptTypes::unspecified)
                 << interruptTypeShift) |
                lookupNibble(*watchdogStatus, "ExpiredTimerUse", timerUseType,
                             watchdogTimerUse::unspecified));

            logData.push_back(name);
            logData.push_back(action);
            logData.push_back(objPath);
            logData.push_back("SensorWatchdog2");
            auto wdt_nolog = watchdogStatus->find("LogTimeout");
            if (wdt_nolog != watchdogStatus->end())
            {
                const bool* logEnabled = std::get_if<bool>(&wdt_nolog->second);
                if (logEnabled != nullptr && *logEnabled)
                {
                    addSelEntry(conn, logData, eventData, true,
                                this->sensorNumber);
                }
            }
        };

    watchdogEventMatcher = std::make_shared<sdbusplus::bus::match::match>(
        static_cast<sdbusplus::bus::bus&>(*conn),
        "type='signal',interface='xyz.openbmc_project.Watchdog',"
        "member='Timeout'",
        std::move(watchdogEventMatcherCallback));

    auto preTimeoutMatcherCallback =
        [this, conn, objPath](sdbusplus::message::message& msg) mutable {
            std::string preTimeoutAction;
            try
            {
                msg.read(preTimeoutAction);
            }
            catch (const sdbusplus::exception_t& e)
            {
                lg2::error(
                    "Malformed pre-timeout signal from '{PATH}', no SEL entry "
                    "will be logged: {ERR}",
                    "PATH", msg.get_path(), "ERR", e.what());
                return;
            }

            auto watchdogStatus = getWatchdogStatus(conn, msg);
            if (!watchdogStatus)
            {
                return;
            }

            // State must track the interrupt even when SEL logging is off
            updateState(sensorInterface,
                        static_cast<uint16_t>(
                            1U << static_cast<uint8_t>(
                                watchdogEvents::timerInterrupt)));

            auto logTimeout = watchdogStatus->find("LogTimeout");
            if (logTimeout == watchdogStatus->end())
            {
                return;
            }

            const bool* logEnabled = std::get_if<bool>(&logTimeout->second);
            if (logEnabled == nullptr || !*logEnabled)
            {
                return;
            }

            // SEL event data is three bytes where 0xFF means unspecified
            std::vector<uint8_t> eventData(selEvtDataMaxSize, 0xFF);
            eventData[0] = static_cast<uint8_t>(watchdogEvents::timerInterrupt);

            // The interrupt that actually fired is carried by the signal
            // payload.
            eventData[1] = static_cast<uint8_t>(
                (lookupNibble(preTimeoutAction, interruptType,
                              watchdogInterruptTypes::unspecified)
                 << interruptTypeShift) |
                lookupNibble(*watchdogStatus, "CurrentTimerUse", timerUseType,
                             watchdogTimerUse::unspecified));

            std::vector<std::string> logData;
            std::string_view interrupt = preTimeoutAction;
            interrupt.remove_prefix(
                std::min(interrupt.find_last_of(".") + 1, interrupt.size()));

            logData.push_back(name);
            logData.push_back(std::string(interrupt));
            logData.push_back(objPath);
            logData.push_back("SensorWatchdog2");

            addSelEntry(conn, logData, eventData, true, this->sensorNumber);
        };

    watchdogPreTimeoutMatcher = std::make_shared<sdbusplus::bus::match::match>(
        static_cast<sdbusplus::bus::bus&>(*conn),
        "type='signal',interface='xyz.openbmc_project.Watchdog',"
        "member='PreTimeoutInterruptOccurred'",
        std::move(preTimeoutMatcherCallback));
}

WatchdogSensor::~WatchdogSensor()
{
    objServer.remove_interface(sensorInterface);
}
