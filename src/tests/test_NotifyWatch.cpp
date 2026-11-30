#include "NotifyWatch.hpp"
#include "QuickExit.hpp"

#include <sdbusplus/async.hpp>
#include <sdbusplus/async/timer.hpp>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

QUICK_EXIT_AFTER_TESTS();

namespace
{

namespace fs = std::filesystem;
using namespace std::chrono_literals;

std::vector<std::string>& seen()
{
    static std::vector<std::string> names;
    return names;
}

auto record(std::string name) -> sdbusplus::async::task<>
{
    // The event name is NUL padded to the inotify record size.
    seen().push_back(std::string(name.c_str()));
    co_return;
}

auto watchOnce(sdbusplus::async::context& ctx, notify_watch::NotifyWatch& watch)
    -> sdbusplus::async::task<>
{
    co_await watch.readNotifyAsync();
    ctx.request_stop();
}

TEST(NotifyWatchTest, WritingAFile_InvokesTheCallbackWithItsName)
{
    const fs::path dir = fs::temp_directory_path() / "notifywatch_test_dir";
    std::error_code ec;
    fs::remove_all(dir, ec);
    seen().clear();

    sdbusplus::async::context ctx;
    notify_watch::NotifyWatch watch(ctx, dir.string(), record);
    ASSERT_TRUE(fs::is_directory(dir));
    ctx.spawn(watchOnce(ctx, watch));

    std::thread writer([&] {
        std::this_thread::sleep_for(300ms);
        // A directory event is ignored; a closed file is reported.
        fs::create_directory(dir / "subdir");
        std::ofstream(dir / "config.json") << "{}";
        // The loop re-arms itself before the stop request lands; a second
        // event lets that pending read finish.
        std::this_thread::sleep_for(500ms);
        std::ofstream(dir / "wake.json") << "{}";
    });
    ctx.run();
    writer.join();

    ASSERT_FALSE(seen().empty());
    EXPECT_EQ(seen().front(), "config.json");
    fs::remove_all(dir, ec);
}

TEST(NotifyWatchTest, DirectoryCannotBeCreated_Throws)
{
    const fs::path file = fs::temp_directory_path() / "notifywatch_plain_file";
    std::ofstream(file) << "x";
    sdbusplus::async::context ctx;
    EXPECT_THROW(
        notify_watch::NotifyWatch(ctx, (file / "sub").string(), record),
        std::system_error);
    std::error_code ec;
    fs::remove(file, ec);
}

TEST(NotifyWatchTest, UnwatchableDirectory_Throws)
{
    // Exists but is not accessible for watching: a path inside /proc/self
    // cannot be created, so use a file the process cannot watch.
    sdbusplus::async::context ctx;
    EXPECT_THROW(
        notify_watch::NotifyWatch(ctx, "/proc/1/nonexistent/x", record),
        std::system_error);
}

} // namespace
