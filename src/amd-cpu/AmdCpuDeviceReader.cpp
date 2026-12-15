// Copyright (c) 2026 AMI, A Lattice Company

#include "AmdCpuDeviceReader.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <array>
#include <charconv>
#include <cstddef>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <system_error>
#include <utility>

namespace
{
// Blocking read of a single hwmon sysfs attribute. Runs on the device worker
// thread only: an unresponsive SB-RMI/I3C device blocks this read in an
// uninterruptible kernel sleep, which must never happen on the main thread.
// Returns nullopt when the attribute cannot be opened, read, or parsed.
std::optional<double> readSysfsValue(const std::string& readPath)
{
    int fd = ::open(readPath.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0)
    {
        return std::nullopt;
    }
    std::array<char, 128> buffer{};
    ssize_t bytesRead = ::pread(fd, buffer.data(), buffer.size() - 1, 0);
    ::close(fd);
    if (bytesRead <= 0)
    {
        return std::nullopt;
    }
    buffer[static_cast<size_t>(bytesRead)] = '\0';
    double value{};
    const auto result =
        std::from_chars(buffer.data(), buffer.data() + bytesRead, value);
    if (result.ec != std::errc{})
    {
        return std::nullopt;
    }
    return value;
}
} // namespace

AmdCpuDeviceReader::AmdCpuDeviceReader() : thread_([this] { run(); }) {}

AmdCpuDeviceReader::~AmdCpuDeviceReader()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    cv_.notify_all();
    // The worker may be parked in an uninterruptible kernel read of a dead
    // device and can never be joined, so detach to keep teardown from blocking.
    // These readers live for the process lifetime; the OS reclaims the thread
    // at exit.
    if (thread_.joinable())
    {
        thread_.detach();
    }
}

void AmdCpuDeviceReader::submit(std::string readPath,
                                std::shared_ptr<Slot> slot)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        queue_.emplace_back(std::move(readPath), std::move(slot));
    }
    cv_.notify_one();
}

void AmdCpuDeviceReader::run()
{
    for (;;)
    {
        std::pair<std::string, std::shared_ptr<Slot>> job;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait(lock, [this] { return stop_ || !queue_.empty(); });
            if (stop_ && queue_.empty())
            {
                return;
            }
            if (queue_.empty())
            {
                continue;
            }
            job = std::move(queue_.front());
            queue_.pop_front();
        }

        // This call may block indefinitely if the device is unresponsive; that
        // only stalls this one device's thread.
        std::optional<double> value = readSysfsValue(job.first);

        std::lock_guard<std::mutex> lock(job.second->mutex);
        job.second->value = value;
        job.second->done = true;
    }
}
