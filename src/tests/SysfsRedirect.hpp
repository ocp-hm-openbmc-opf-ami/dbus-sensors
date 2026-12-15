#pragma once

#include <filesystem>
#include <functional>
#include <string>
#include <string_view>

// Test-only redirection of hard-coded sysfs and device paths.
//
// Many sensor daemons read fixed locations such as /sys/class/hwmon or
// /dev/i2c-N, which cannot be populated in a unit-test container. Linking
// SysfsRedirect.cpp into a test executable interposes the libc path entry
// points used by libstdc++ and production code (open, openat, fopen, stat,
// lstat, readlink, realpath and their _FORTIFY_SOURCE variants). While a
// FakeSysfs instance is alive, absolute paths that start with one of the
// redirected prefixes are served from its temporary directory instead.
//
// Rules for building fake trees:
// - Symbolic links must be relative; the kernel resolves absolute link
//   targets against the real filesystem.
// - realpath() results inside the fake root are mapped back to their
//   original /sys/... spelling, so production string checks still work.
namespace sysfs_redirect
{

// Returns the path that `path` is redirected to, or `path` unchanged.
std::string mapPath(std::string_view path);

// Handler for ioctl() calls on descriptors opened on a fake "/dev/i2c-*"
// path while a FakeSysfs is alive. It returns the ioctl() result and sets
// errno itself on failure. Without a handler such ioctls fail with ENOTTY,
// like they do on a regular file. The handler is cleared when the FakeSysfs
// is destroyed.
using I2cIoctlHandler = std::function<int(unsigned long request, void* arg)>;
void setI2cIoctlHandler(I2cIoctlHandler handler);

class FakeSysfs
{
  public:
    FakeSysfs();
    ~FakeSysfs();

    FakeSysfs(const FakeSysfs&) = delete;
    FakeSysfs(FakeSysfs&&) = delete;
    FakeSysfs& operator=(const FakeSysfs&) = delete;
    FakeSysfs& operator=(FakeSysfs&&) = delete;

    // Location in the temporary tree that backs an absolute fake path.
    std::filesystem::path real(const std::filesystem::path& fakePath) const;

    // Creates `fakePath` (and parents) with the given content.
    void writeFile(const std::filesystem::path& fakePath,
                   std::string_view content) const;

    // Creates directory `fakePath` and its parents.
    void makeDirs(const std::filesystem::path& fakePath) const;

    // Creates symlink `fakePath` pointing to absolute fake path `target`;
    // the link is stored relative so it resolves inside the fake tree.
    void link(const std::filesystem::path& fakePath,
              const std::filesystem::path& target) const;

    void remove(const std::filesystem::path& fakePath) const;

    const std::filesystem::path& root() const
    {
        return rootDir;
    }

  private:
    std::filesystem::path rootDir;
};

} // namespace sysfs_redirect
