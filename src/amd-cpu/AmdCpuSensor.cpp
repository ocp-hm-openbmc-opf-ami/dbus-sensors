// Copyright (c) 2026 AMI, A Lattice Company

#include "AmdCpuSensor.hpp"

#include "AmdCpuDeviceReader.hpp"
#include "SensorPaths.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"
#include "sensor.hpp"

#include <boost/asio/error.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/steady_timer.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

static constexpr const char* sensorPathNamespace =
    "/xyz/openbmc_project/sensors/";

AmdCpuSensor::AmdCpuSensor(
    const std::string& path, const std::string& objectType,
    sdbusplus::asio::object_server& objectServer,
    std::shared_ptr<sdbusplus::asio::connection>& conn,
    boost::asio::io_context& io, const std::string& sensorName,
    std::vector<thresholds::Threshold>&& thresholdsIn,
    const std::string& sensorConfiguration, const std::string& sensorUnits,
    double max, double min, unsigned int factor, uint16_t sensorNumber,
    uint8_t lun, PowerState readState,
    std::shared_ptr<AmdCpuDeviceReader> deviceReader) :
    Sensor(escapeName(sensorName), std::move(thresholdsIn), sensorConfiguration,
           objectType, false, false, max, min, conn, readState, sensorNumber,
           lun),
    objServer(objectServer), waitTimer(io),
    deviceReader(std::move(deviceReader)), path(path), sensorFactor(factor)
{
    std::string dbusPath =
        sensorPathNamespace + sensor_paths::getPathForUnits(sensorUnits) + "/" +
        name;

    sensorInterface = objectServer.add_interface(
        dbusPath, "xyz.openbmc_project.Sensor.Value");

    for (const auto& threshold : thresholds)
    {
        std::string interface = thresholds::getInterface(threshold.level);
        thresholdInterfaces[static_cast<size_t>(threshold.level)] =
            objectServer.add_interface(dbusPath, interface);
    }

    // Must be called before initializing the association below.
    setInitialProperties(sensorUnits);

    association = objectServer.add_interface(dbusPath, association::interface);
    createInventoryAssoc(conn, association, configurationPath);
}

AmdCpuSensor::~AmdCpuSensor()
{
    waitTimer.cancel();
    objServer.remove_interface(sensorInterface);
    for (const auto& iface : thresholdInterfaces)
    {
        objServer.remove_interface(iface);
    }
    objServer.remove_interface(association);
}

void AmdCpuSensor::setupRead()
{
    if (!readingStateGood())
    {
        markAvailable(false);
        updateValue(std::numeric_limits<double>::quiet_NaN());
        // Abandon any in-flight read; its result is no longer wanted. The
        // worker keeps the shared slot alive until its read returns.
        pendingSlot.reset();
        missedReads = 0;
        restartRead();
        return;
    }

    // Apply the result of the previously submitted read, if the worker has
    // finished it.
    if (pendingSlot)
    {
        bool done = false;
        std::optional<double> value;
        {
            std::lock_guard<std::mutex> lock(pendingSlot->mutex);
            done = pendingSlot->done;
            if (done)
            {
                value = pendingSlot->value;
            }
        }

        if (!done)
        {
            // Still in flight: the device is slow or unresponsive. Do not queue
            // another read (at most one is outstanding per sensor, so a wedged
            // device cannot accumulate work). Report unavailable after a few
            // misses so stale data is not published.
            if (++missedReads >= maxMissedReads)
            {
                markAvailable(false);
                updateValue(std::numeric_limits<double>::quiet_NaN());
            }
            restartRead();
            return;
        }

        pendingSlot.reset();
        missedReads = 0;
        if (value)
        {
            rawValue = *value;
            updateValue(rawValue / sensorFactor);
        }
        else
        {
            incrementError();
        }
    }

    // Submit the next read to the device worker thread; it fills the slot,
    // which is checked on the following poll.
    pendingSlot = std::make_shared<AmdCpuDeviceReader::Slot>();
    deviceReader->submit(path, pendingSlot);
    restartRead();
}

void AmdCpuSensor::restartRead()
{
    std::weak_ptr<AmdCpuSensor> weakRef = weak_from_this();
    waitTimer.expires_after(std::chrono::milliseconds(pollTime));
    waitTimer.async_wait([weakRef](const boost::system::error_code& ec) {
        if (ec == boost::asio::error::operation_aborted)
        {
            return;
        }
        std::shared_ptr<AmdCpuSensor> self = weakRef.lock();
        if (self)
        {
            self->setupRead();
        }
    });
}

void AmdCpuSensor::checkThresholds()
{
    if (!readingStateGood())
    {
        return;
    }
    thresholds::checkThresholds(this);
}
