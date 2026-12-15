// The interposed functions must be real out-of-line definitions with their
// plain symbol names, so the fortified inline wrappers and the
// _FILE_OFFSET_BITS=64 assembler-name redirects (open -> open64, ...) from
// the C library headers are disabled here. On 64-bit targets off_t is 64-bit
// either way.
#undef _FORTIFY_SOURCE
#undef _FILE_OFFSET_BITS

#include "SysfsRedirect.hpp"

#include <dlfcn.h>
#include <fcntl.h>
#include <sys/inotify.h>
#include <sys/stat.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>

namespace sysfs_redirect
{

namespace
{

constexpr std::array<std::string_view, 5> redirectedPrefixes = {
    "/sys/", "/dev/i2c-", "/dev/peci-", "/var/debugapisensor",
    "/var/lib/cablemonitor"};

std::mutex rootMutex;
std::string activeRoot;          // guarded by rootMutex
std::atomic<bool> active{false}; // fast path when no FakeSysfs exists
std::set<int> i2cFds;            // guarded by rootMutex
I2cIoctlHandler i2cHandler;      // guarded by rootMutex

// Remembers descriptors opened on a fake /dev/i2c-* device.
int trackI2c(std::string_view path, int fd)
{
    if (fd >= 0 && active.load() && path.starts_with("/dev/i2c-"))
    {
        std::lock_guard<std::mutex> lock(rootMutex);
        i2cFds.insert(fd);
    }
    return fd;
}

void untrackI2c(int fd)
{
    if (active.load())
    {
        std::lock_guard<std::mutex> lock(rootMutex);
        i2cFds.erase(fd);
    }
}

bool isRedirected(std::string_view path)
{
    for (const auto& prefix : redirectedPrefixes)
    {
        if (path.starts_with(prefix))
        {
            return true;
        }
    }
    return false;
}

template <typename Fn>
Fn realFunction(const char* name)
{
    void* sym = dlsym(RTLD_NEXT, name);
    if (sym == nullptr)
    {
        std::abort();
    }
    return reinterpret_cast<Fn>(sym);
}

// Maps a realpath() result inside the fake root back to its /sys spelling.
char* unmapResolved(char* resolved)
{
    if (resolved == nullptr || !active.load())
    {
        return resolved;
    }
    std::lock_guard<std::mutex> lock(rootMutex);
    if (activeRoot.empty())
    {
        return resolved;
    }
    std::string_view view(resolved);
    if (view.starts_with(activeRoot) && view.size() > activeRoot.size() &&
        view[activeRoot.size()] == '/')
    {
        std::string original(view.substr(activeRoot.size()));
        std::memmove(resolved, original.c_str(), original.size() + 1);
    }
    return resolved;
}

} // namespace

std::string mapPath(std::string_view path)
{
    if (!active.load() || !isRedirected(path))
    {
        return std::string(path);
    }
    std::lock_guard<std::mutex> lock(rootMutex);
    if (activeRoot.empty())
    {
        return std::string(path);
    }
    return activeRoot + std::string(path);
}

FakeSysfs::FakeSysfs()
{
    auto tmpl = std::to_array("/tmp/fakesysfsXXXXXX");
    if (mkdtemp(tmpl.data()) == nullptr)
    {
        throw std::runtime_error("mkdtemp failed");
    }
    // Resolve /tmp symlinks so realpath() results can be mapped back.
    rootDir = std::filesystem::canonical(tmpl.data());
    // Parent of redirected locations such as /var/lib/cablemonitor.
    std::filesystem::create_directories(rootDir / "var" / "lib");
    std::lock_guard<std::mutex> lock(rootMutex);
    if (!activeRoot.empty())
    {
        throw std::logic_error("only one FakeSysfs may be active");
    }
    activeRoot = rootDir.string();
    active.store(true);
}

void setI2cIoctlHandler(I2cIoctlHandler handler)
{
    std::lock_guard<std::mutex> lock(rootMutex);
    i2cHandler = std::move(handler);
}

FakeSysfs::~FakeSysfs()
{
    {
        std::lock_guard<std::mutex> lock(rootMutex);
        active.store(false);
        activeRoot.clear();
        i2cFds.clear();
        i2cHandler = nullptr;
    }
    std::error_code ec;
    std::filesystem::remove_all(rootDir, ec);
}

std::filesystem::path FakeSysfs::real(
    const std::filesystem::path& fakePath) const
{
    return rootDir.string() + fakePath.string();
}

void FakeSysfs::writeFile(const std::filesystem::path& fakePath,
                          std::string_view content) const
{
    auto target = real(fakePath);
    std::filesystem::create_directories(target.parent_path());
    std::ofstream out(target, std::ios::trunc);
    out << content;
}

void FakeSysfs::makeDirs(const std::filesystem::path& fakePath) const
{
    std::filesystem::create_directories(real(fakePath));
}

void FakeSysfs::link(const std::filesystem::path& fakePath,
                     const std::filesystem::path& target) const
{
    auto linkPath = real(fakePath);
    std::filesystem::create_directories(linkPath.parent_path());
    std::filesystem::create_symlink(
        std::filesystem::relative(target, fakePath.parent_path()), linkPath);
}

void FakeSysfs::remove(const std::filesystem::path& fakePath) const
{
    std::filesystem::remove_all(real(fakePath));
}

} // namespace sysfs_redirect

using sysfs_redirect::mapPath;

// NOLINTBEGIN(cppcoreguidelines-pro-type-vararg,cert-dcl58-cpp)
extern "C"
{
int open(const char* path, int flags, ...)
{
    static auto realOpen =
        sysfs_redirect::realFunction<int (*)(const char*, int, ...)>("open");
    mode_t mode = 0;
    if ((flags & (O_CREAT | O_TMPFILE)) != 0)
    {
        va_list args;
        va_start(args, flags);
        mode = va_arg(args, mode_t);
        va_end(args);
    }
    return sysfs_redirect::trackI2c(
        path, realOpen(mapPath(path).c_str(), flags, mode));
}

int open64(const char* path, int flags, ...)
{
    static auto realOpen =
        sysfs_redirect::realFunction<int (*)(const char*, int, ...)>("open64");
    mode_t mode = 0;
    if ((flags & (O_CREAT | O_TMPFILE)) != 0)
    {
        va_list args;
        va_start(args, flags);
        mode = va_arg(args, mode_t);
        va_end(args);
    }
    return sysfs_redirect::trackI2c(
        path, realOpen(mapPath(path).c_str(), flags, mode));
}

int __open_2(const char* path, int flags)
{
    static auto realOpen =
        sysfs_redirect::realFunction<int (*)(const char*, int)>("__open_2");
    return sysfs_redirect::trackI2c(path,
                                    realOpen(mapPath(path).c_str(), flags));
}

int __open64_2(const char* path, int flags)
{
    static auto realOpen =
        sysfs_redirect::realFunction<int (*)(const char*, int)>("__open64_2");
    return sysfs_redirect::trackI2c(path,
                                    realOpen(mapPath(path).c_str(), flags));
}

int openat64(int dirfd, const char* path, int flags, ...)
{
    static auto realOpenat =
        sysfs_redirect::realFunction<int (*)(int, const char*, int, ...)>(
            "openat64");
    mode_t mode = 0;
    if ((flags & (O_CREAT | O_TMPFILE)) != 0)
    {
        va_list args;
        va_start(args, flags);
        mode = va_arg(args, mode_t);
        va_end(args);
    }
    return sysfs_redirect::trackI2c(
        path, realOpenat(dirfd, mapPath(path).c_str(), flags, mode));
}

int __openat64_2(int dirfd, const char* path, int flags)
{
    static auto realOpenat =
        sysfs_redirect::realFunction<int (*)(int, const char*, int)>(
            "__openat64_2");
    return sysfs_redirect::trackI2c(
        path, realOpenat(dirfd, mapPath(path).c_str(), flags));
}

int openat(int dirfd, const char* path, int flags, ...)
{
    static auto realOpenat =
        sysfs_redirect::realFunction<int (*)(int, const char*, int, ...)>(
            "openat");
    mode_t mode = 0;
    if ((flags & (O_CREAT | O_TMPFILE)) != 0)
    {
        va_list args;
        va_start(args, flags);
        mode = va_arg(args, mode_t);
        va_end(args);
    }
    return sysfs_redirect::trackI2c(
        path, realOpenat(dirfd, mapPath(path).c_str(), flags, mode));
}

int __openat_2(int dirfd, const char* path, int flags)
{
    static auto realOpenat =
        sysfs_redirect::realFunction<int (*)(int, const char*, int)>(
            "__openat_2");
    return sysfs_redirect::trackI2c(
        path, realOpenat(dirfd, mapPath(path).c_str(), flags));
}

FILE* fopen(const char* path, const char* mode)
{
    static auto realFopen =
        sysfs_redirect::realFunction<FILE* (*)(const char*, const char*)>(
            "fopen");
    return realFopen(mapPath(path).c_str(), mode);
}

FILE* fopen64(const char* path, const char* mode)
{
    static auto realFopen =
        sysfs_redirect::realFunction<FILE* (*)(const char*, const char*)>(
            "fopen64");
    return realFopen(mapPath(path).c_str(), mode);
}

int mkdir(const char* path, mode_t mode) noexcept
{
    static auto realMkdir =
        sysfs_redirect::realFunction<int (*)(const char*, mode_t)>("mkdir");
    return realMkdir(mapPath(path).c_str(), mode);
}

int inotify_add_watch(int fd, const char* path, uint32_t mask) noexcept
{
    static auto realWatch =
        sysfs_redirect::realFunction<int (*)(int, const char*, uint32_t)>(
            "inotify_add_watch");
    return realWatch(fd, mapPath(path).c_str(), mask);
}

int stat(const char* path, struct stat* buf) noexcept
{
    static auto realStat =
        sysfs_redirect::realFunction<int (*)(const char*, struct stat*)>(
            "stat");
    return realStat(mapPath(path).c_str(), buf);
}

int lstat(const char* path, struct stat* buf) noexcept
{
    static auto realLstat =
        sysfs_redirect::realFunction<int (*)(const char*, struct stat*)>(
            "lstat");
    return realLstat(mapPath(path).c_str(), buf);
}

int stat64(const char* path, struct stat64* buf) noexcept
{
    static auto realStat =
        sysfs_redirect::realFunction<int (*)(const char*, struct stat64*)>(
            "stat64");
    return realStat(mapPath(path).c_str(), buf);
}

int lstat64(const char* path, struct stat64* buf) noexcept
{
    static auto realLstat =
        sysfs_redirect::realFunction<int (*)(const char*, struct stat64*)>(
            "lstat64");
    return realLstat(mapPath(path).c_str(), buf);
}

int access(const char* path, int mode) noexcept
{
    static auto realAccess =
        sysfs_redirect::realFunction<int (*)(const char*, int)>("access");
    return realAccess(mapPath(path).c_str(), mode);
}

ssize_t readlink(const char* path, char* buf, size_t size) noexcept
{
    static auto realReadlink =
        sysfs_redirect::realFunction<ssize_t (*)(const char*, char*, size_t)>(
            "readlink");
    return realReadlink(mapPath(path).c_str(), buf, size);
}

ssize_t __readlink_chk(const char* path, char* buf, size_t size, size_t bufSize)
{
    static auto realChk = sysfs_redirect::realFunction<ssize_t (*)(
        const char*, char*, size_t, size_t)>("__readlink_chk");
    return realChk(mapPath(path).c_str(), buf, size, bufSize);
}

char* realpath(const char* path, char* resolved) noexcept
{
    static auto realRealpath =
        sysfs_redirect::realFunction<char* (*)(const char*, char*)>("realpath");
    return sysfs_redirect::unmapResolved(
        realRealpath(mapPath(path).c_str(), resolved));
}

char* __realpath_chk(const char* path, char* resolved, size_t resolvedLen)
{
    static auto realChk =
        sysfs_redirect::realFunction<char* (*)(const char*, char*, size_t)>(
            "__realpath_chk");
    return sysfs_redirect::unmapResolved(
        realChk(mapPath(path).c_str(), resolved, resolvedLen));
}

int close(int fd)
{
    static auto realClose = sysfs_redirect::realFunction<int (*)(int)>("close");
    sysfs_redirect::untrackI2c(fd);
    return realClose(fd);
}

int ioctl(int fd, unsigned long request, ...)
{
    static auto realIoctl =
        sysfs_redirect::realFunction<int (*)(int, unsigned long, ...)>("ioctl");
    va_list args;
    va_start(args, request);
    void* arg = va_arg(args, void*);
    va_end(args);

    if (sysfs_redirect::active.load())
    {
        sysfs_redirect::I2cIoctlHandler handler;
        bool tracked = false;
        {
            std::lock_guard<std::mutex> lock(sysfs_redirect::rootMutex);
            tracked = sysfs_redirect::i2cFds.contains(fd);
            handler = sysfs_redirect::i2cHandler;
        }
        if (tracked)
        {
            if (!handler)
            {
                errno = ENOTTY;
                return -1;
            }
            return handler(request, arg);
        }
    }
    return realIoctl(fd, request, arg);
}

} // extern "C"
// NOLINTEND(cppcoreguidelines-pro-type-vararg,cert-dcl58-cpp)
