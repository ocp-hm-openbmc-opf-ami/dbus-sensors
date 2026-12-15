#pragma once

#include <Discrete.hpp>
#include <Utils.hpp>
#include <boost/asio/posix/stream_descriptor.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <xyz/openbmc_project/Association/Definitions/server.hpp>

#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

enum class watchdogEvents : uint8_t
{
    noAction = 0x00,
    hardReset = 0x01,
    powerDown = 0x02,
    powerCycle = 0x03,
    timerInterrupt = 0x08,
};

enum class watchdogInterruptTypes : uint8_t
{
    none = 0x00,
    SMI = 0x01,
    NMI = 0x02,
    messageInterrupt = 0x03,
    unspecified = 0x0f,
};

enum class watchdogTimerUse : uint8_t
{
    reserved = 0x00,
    BIOSFRB2 = 0x01,
    BIOSPOST = 0x02,
    OSLoad = 0x03,
    SMSOS = 0x04,
    OEM = 0x05,
    unspecified = 0x0f,
};

// Event Data 2 packs the interrupt type in [7:4] and the timer use in [3:0]
static constexpr int interruptTypeShift = 4;

static constexpr size_t selEvtDataMaxSize = 3;

namespace fs = std::filesystem;

struct CmpStr
{
    bool operator()(const char* a, const char* b) const
    {
        return std::strcmp(a, b) < 0;
    }
};

const static boost::container::flat_map<const char*, watchdogEvents, CmpStr>
    eventType{{
        {"None", watchdogEvents::noAction},
        {"HardReset", watchdogEvents::hardReset},
        {"PowerOff", watchdogEvents::powerDown},
        {"PowerCycle", watchdogEvents::powerCycle},
    }};

const static boost::container::flat_map<const char*, watchdogInterruptTypes,
                                        CmpStr>
    interruptType{{
        {"None", watchdogInterruptTypes::none},
        {"SMI", watchdogInterruptTypes::SMI},
        {"NMI", watchdogInterruptTypes::NMI},
        {"MI", watchdogInterruptTypes::messageInterrupt},
    }};

const static boost::container::flat_map<const char*, watchdogTimerUse, CmpStr>
    timerUseType{{
        {"Reserved", watchdogTimerUse::reserved},
        {"BIOSFRB2", watchdogTimerUse::BIOSFRB2},
        {"BIOSPOST", watchdogTimerUse::BIOSPOST},
        {"OSLoad", watchdogTimerUse::OSLoad},
        {"SMSOS", watchdogTimerUse::SMSOS},
        {"OEM", watchdogTimerUse::OEM},
    }};

class WatchdogSensor :
    public Discrete,
    public std::enable_shared_from_this<WatchdogSensor>
{
  public:
    WatchdogSensor(
        sdbusplus::asio::object_server& objectServer,
        std::shared_ptr<sdbusplus::asio::connection>& conn,
        /*boost::asio::io_service& io,*/ const std::string& sensorName,
        const std::string& sensorConfiguration, uint16_t sensorNumber,
        uint8_t lun);
    ~WatchdogSensor() override;

    std::string status;

  private:
    sdbusplus::asio::object_server& objServer;
    std::shared_ptr<sdbusplus::bus::match::match> watchdogEventMatcher;
    std::shared_ptr<sdbusplus::bus::match::match> watchdogPreTimeoutMatcher;
};
