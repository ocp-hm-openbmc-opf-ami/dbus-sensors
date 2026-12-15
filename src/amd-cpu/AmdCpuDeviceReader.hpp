// Copyright (c) 2026 AMI, A Lattice Company
#pragma once

#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>

// One background reader thread per hwmon device. A sysfs read of an
// unresponsive SB-RMI/I3C device blocks uninterruptibly in the kernel ("D"
// state, e.g. sbrmi_wait_status); running each device's reads on its own
// std::thread keeps one wedged device from stalling the main event loop (and
// therefore D-Bus) or the other devices.
//
// Why a thread is required at all:
//   The read cannot be made non-blocking from the event loop. sysfs/kernfs
//   ignores O_NONBLOCK, has no useful poll() readiness, and the asio io_uring
//   backend runs kernfs reads INLINE on the submitting thread (that was the
//   original freeze). An uninterruptible read also cannot be aborted with a
//   timeout or signal. A separate OS thread is the only way to contain it.
//
// Why std::thread and not a boost::asio thread pool:
//   This build sets -DBOOST_ASIO_DISABLE_THREADS, which only configures
//   *Boost.Asio*: it drops Asio's internal locking and refuses to create Asio
//   threads (boost::asio::thread_pool throws at construction). Its one
//   requirement is that a single thread drive the io_context. That invariant is
//   honoured here: this worker thread NEVER touches Boost.Asio, sdbusplus, or
//   D-Bus - it only does raw open()/pread() and writes the result into a
//   std::mutex-guarded Slot. The owning sensor reads that Slot and performs all
//   asio/D-Bus work on the main thread. std::thread is the C++ standard library
//   and is unaffected by the Asio flag, so it is safe to use.
class AmdCpuDeviceReader
{
  public:
    // Result of a single read, shared between the worker thread and the sensor
    // that requested it.
    struct Slot
    {
        std::mutex mutex;
        // Last read value; nullopt when the attribute could not be read/parsed.
        std::optional<double> value;
        // Set true by the worker once this request has been serviced.
        bool done = false;
    };

    AmdCpuDeviceReader();
    ~AmdCpuDeviceReader();
    AmdCpuDeviceReader(const AmdCpuDeviceReader&) = delete;
    AmdCpuDeviceReader& operator=(const AmdCpuDeviceReader&) = delete;
    AmdCpuDeviceReader(AmdCpuDeviceReader&&) = delete;
    AmdCpuDeviceReader& operator=(AmdCpuDeviceReader&&) = delete;

    // Queue a blocking read of readPath. The worker fills *slot and sets
    // slot->done. Reads for one device are serialized on its single thread, so
    // a wedged device holds up only its own queue, never another device.
    void submit(std::string readPath, std::shared_ptr<Slot> slot);

  private:
    void run();

    std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<std::pair<std::string, std::shared_ptr<Slot>>> queue_;
    bool stop_ = false;
    std::thread thread_;
};
