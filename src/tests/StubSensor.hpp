#pragma once

#include "Thresholds.hpp"
#include "Utils.hpp"
#include "sensor.hpp"

#include <sdbusplus/asio/connection.hpp>

#include <memory>
#include <string>
#include <utility>
#include <vector>

// Test-only concrete Sensor. checkThresholds() forwards to the production
// thresholds::checkThresholds() and records how often it was called.
struct StubSensor : public Sensor
{
    StubSensor(std::vector<thresholds::Threshold>&& thresholdData,
               std::shared_ptr<sdbusplus::asio::connection>& conn,
               PowerState readState = PowerState::always,
               bool isSettable = false, bool isMutable = false,
               double max = 100.0, double min = 0.0,
               const std::string& name = "Stub Sensor") :
        Sensor(name, std::move(thresholdData),
               "/xyz/openbmc_project/inventory/system/board/Stub", "TestType",
               isSettable, isMutable, max, min, conn, readState)
    {}

    void checkThresholds() override
    {
        ++checkCount;
        lastCheckResult = thresholds::checkThresholds(this);
    }

    int checkCount = 0;
    bool lastCheckResult = true;
};
