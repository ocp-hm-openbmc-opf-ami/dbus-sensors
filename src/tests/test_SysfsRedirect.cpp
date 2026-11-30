#include "SysfsRedirect.hpp"

#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace
{

namespace fs = std::filesystem;
using sysfs_redirect::FakeSysfs;

TEST(SysfsRedirectTest, MapPath_NoFakeTree_Unchanged)
{
    EXPECT_EQ(sysfs_redirect::mapPath("/sys/class/hwmon"), "/sys/class/hwmon");
}

TEST(SysfsRedirectTest, MapPath_FakeTree_RedirectsOnlyPrefixes)
{
    FakeSysfs fake;
    EXPECT_EQ(sysfs_redirect::mapPath("/sys/class/hwmon"),
              fake.root().string() + "/sys/class/hwmon");
    EXPECT_EQ(sysfs_redirect::mapPath("/dev/i2c-3"),
              fake.root().string() + "/dev/i2c-3");
    EXPECT_EQ(sysfs_redirect::mapPath("/tmp/x"), "/tmp/x");
    EXPECT_EQ(sysfs_redirect::mapPath("relative/sys/x"), "relative/sys/x");
}

TEST(SysfsRedirectTest, Filesystem_ExistsIterateAndRead_UseFakeTree)
{
    FakeSysfs fake;
    fake.writeFile("/sys/class/hwmon/hwmon7/name", "tmp75\n");
    fake.writeFile("/sys/class/hwmon/hwmon7/temp1_input", "42000\n");

    EXPECT_TRUE(fs::exists("/sys/class/hwmon/hwmon7/name"));
    EXPECT_FALSE(fs::exists("/sys/class/hwmon/hwmon8"));

    std::vector<std::string> names;
    for (const auto& entry : fs::directory_iterator("/sys/class/hwmon/hwmon7"))
    {
        names.push_back(entry.path().filename().string());
    }
    std::sort(names.begin(), names.end());
    EXPECT_EQ(names, (std::vector<std::string>{"name", "temp1_input"}));

    size_t recursive = 0;
    for (auto it = fs::recursive_directory_iterator("/sys/class");
         it != fs::recursive_directory_iterator(); ++it)
    {
        ++recursive;
    }
    EXPECT_EQ(recursive, 4U);

    std::ifstream in("/sys/class/hwmon/hwmon7/temp1_input");
    std::string line;
    std::getline(in, line);
    EXPECT_EQ(line, "42000");
}

TEST(SysfsRedirectTest, WritesAndRawOpen_UseFakeTree)
{
    FakeSysfs fake;
    fake.makeDirs("/sys/bus/i2c/devices/i2c-4");
    {
        std::ofstream out("/sys/bus/i2c/devices/i2c-4/new_device");
        out << "tmp75 0x48\n";
    }
    std::ifstream check(fake.real("/sys/bus/i2c/devices/i2c-4/new_device"));
    std::string line;
    std::getline(check, line);
    EXPECT_EQ(line, "tmp75 0x48");

    fake.writeFile("/dev/i2c-4", "");
    int flags = O_RDWR; // non-constant flags take the __open_2 path
    int fd = ::open("/dev/i2c-4", flags);
    ASSERT_GE(fd, 0);
    close(fd);
    EXPECT_EQ(::access("/dev/i2c-4", F_OK), 0);
    EXPECT_NE(::access("/dev/i2c-5", F_OK), 0);
}

TEST(SysfsRedirectTest, Symlinks_RelativeAndCanonical_MappedBack)
{
    FakeSysfs fake;
    fake.makeDirs("/sys/devices/platform/ahb/1e78a000.i2c/hwmon/hwmon3");
    fake.link("/sys/class/hwmon/hwmon3",
              "/sys/devices/platform/ahb/1e78a000.i2c/hwmon/hwmon3");

    EXPECT_TRUE(fs::is_directory("/sys/class/hwmon/hwmon3"));
    EXPECT_TRUE(fs::is_symlink("/sys/class/hwmon/hwmon3"));
    EXPECT_EQ(fs::read_symlink("/sys/class/hwmon/hwmon3"),
              "../../devices/platform/ahb/1e78a000.i2c/hwmon/hwmon3");
    EXPECT_EQ(fs::canonical("/sys/class/hwmon/hwmon3"),
              "/sys/devices/platform/ahb/1e78a000.i2c/hwmon/hwmon3");
}

TEST(SysfsRedirectTest, FakeTreeDestroyed_RedirectionStops)
{
    {
        FakeSysfs fake;
        fake.writeFile("/sys/fake-only", "x");
        EXPECT_TRUE(fs::exists("/sys/fake-only"));
    }
    EXPECT_FALSE(fs::exists("/sys/fake-only"));
}

TEST(SysfsRedirectTest, I2cIoctl_FakeDevice_RoutedToHandler)
{
    FakeSysfs fake;
    fake.writeFile("/dev/i2c-3", "");
    fake.writeFile("/sys/other", "");

    // Without a handler the ioctl fails like on a regular file.
    int fd = ::open("/dev/i2c-3", O_RDWR);
    ASSERT_GE(fd, 0);
    errno = 0;
    EXPECT_EQ(::ioctl(fd, 0x0703, 0x50), -1);
    EXPECT_EQ(errno, ENOTTY);

    unsigned long lastRequest = 0;
    sysfs_redirect::setI2cIoctlHandler(
        [&lastRequest](unsigned long request, void*) {
            lastRequest = request;
            return 7;
        });
    EXPECT_EQ(::ioctl(fd, 0x0705, nullptr), 7);
    EXPECT_EQ(lastRequest, 0x0705UL);

    // Descriptors on other paths are not routed, and closed ones are
    // forgotten.
    int other = ::open("/sys/other", O_RDONLY);
    ASSERT_GE(other, 0);
    errno = 0;
    EXPECT_EQ(::ioctl(other, 0x0705, nullptr), -1);
    EXPECT_NE(lastRequest, 0UL + 1);
    close(other);
    close(fd);
    errno = 0;
    EXPECT_EQ(::ioctl(fd, 0x0705, nullptr), -1);
    EXPECT_EQ(errno, EBADF);
}

} // namespace
