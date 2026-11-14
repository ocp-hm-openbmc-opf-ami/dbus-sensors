// Copyright (c) 2026 AMI, A Lattice Company
#pragma once

#include "AmdCpuDeviceReader.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"
#include "sensor.hpp"

#include <boost/asio/io_context.hpp>
#include <boost/asio/steady_timer.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

// Reads an AMD CPU/DIMM power ("powerN_input", Watts) or temperature
// ("tempN_input", degrees C) value from an SB-RMI / SB-TSI (I3C) hwmon sysfs
// file and publishes it as a sensor. The potentially-blocking sysfs read is
// performed on the device's AmdCpuDeviceReader worker thread, not the main
// event loop, so an unresponsive device cannot freeze D-Bus or the other
// sensors. Results are applied here on the main thread via the poll timer.
class AmdCpuSensor :
    public Sensor,
    public std::enable_shared_from_this<AmdCpuSensor>
{
  public:
    static constexpr unsigned int sensorPollMs = 2000;
    // Mark the sensor unavailable after this many consecutive polls with no
    // completed read (device slow or wedged).
    static constexpr unsigned int maxMissedReads = 3;

    AmdCpuSensor(const std::string& path, const std::string& objectType,
                 sdbusplus::asio::object_server& objectServer,
                 std::shared_ptr<sdbusplus::asio::connection>& conn,
                 boost::asio::io_context& io, const std::string& sensorName,
                 std::vector<thresholds::Threshold>&& thresholds,
                 const std::string& sensorConfiguration,
                 const std::string& sensorUnits, double max, double min,
                 unsigned int factor, uint16_t sensorNumber, uint8_t lun,
                 PowerState readState,
                 std::shared_ptr<AmdCpuDeviceReader> deviceReader);
    ~AmdCpuSensor() override;

    void setupRead();

  private:
    sdbusplus::asio::object_server& objServer;
    boost::asio::steady_timer waitTimer;
    // Per-device worker that performs the blocking read off the main thread.
    std::shared_ptr<AmdCpuDeviceReader> deviceReader;
    // Result slot for the read currently in flight; null when none is pending.
    // Keeping at most one in flight means a wedged device cannot pile up work.
    std::shared_ptr<AmdCpuDeviceReader::Slot> pendingSlot;
    std::string path;
    unsigned int sensorFactor;
    size_t pollTime{sensorPollMs};
    unsigned int missedReads{0};

    void restartRead();
    void checkThresholds() override;
};
