#include "FileHandle.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <array>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <utility>

#include <gtest/gtest.h>

namespace
{

bool fdIsOpen(int fd)
{
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg)
    return fcntl(fd, F_GETFD) != -1;
}

class FileHandleTest : public testing::Test
{
  protected:
    FileHandleTest()
    {
        auto tmpl = std::to_array("/tmp/fileHandleXXXXXX");
        dir = mkdtemp(tmpl.data());
        file = dir / "data";
        std::ofstream out(file);
        out << "hello";
    }

    ~FileHandleTest() override
    {
        std::filesystem::remove_all(dir);
    }

    FileHandleTest(const FileHandleTest&) = delete;
    FileHandleTest(FileHandleTest&&) = delete;
    FileHandleTest& operator=(const FileHandleTest&) = delete;
    FileHandleTest& operator=(FileHandleTest&&) = delete;

    std::filesystem::path dir;
    std::filesystem::path file;
};

TEST_F(FileHandleTest, Constructor_ExistingFile_OpensReadableFd)
{
    FileHandle handle(file);

    ASSERT_GE(handle.handle(), 0);
    std::array<char, 5> buf{};
    EXPECT_EQ(read(handle.handle(), buf.data(), buf.size()), 5);
    EXPECT_EQ(std::string(buf.data(), buf.size()), "hello");
}

TEST_F(FileHandleTest, Constructor_ExplicitMode_OpensFd)
{
    FileHandle handle(file, std::ios_base::in);
    EXPECT_GE(handle.handle(), 0);
}

TEST_F(FileHandleTest, Constructor_MissingFile_ThrowsOutOfRange)
{
    EXPECT_THROW(FileHandle(dir / "missing"), std::out_of_range);
}

TEST_F(FileHandleTest, Destructor_OpenFd_ClosesDescriptor)
{
    int fd = -1;
    {
        FileHandle handle(file);
        fd = handle.handle();
        ASSERT_TRUE(fdIsOpen(fd));
    }
    EXPECT_FALSE(fdIsOpen(fd));
}

TEST_F(FileHandleTest, FdConstructor_AdoptsDescriptor_ClosesOnDestruction)
{
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg)
    int raw = open(file.c_str(), O_RDONLY);
    ASSERT_GE(raw, 0);
    {
        FileHandle handle(raw);
        EXPECT_EQ(handle.handle(), raw);
    }
    EXPECT_FALSE(fdIsOpen(raw));
}

TEST_F(FileHandleTest, FdConstructor_NegativeFd_DestructorIsNoop)
{
    FileHandle handle(-1);
    EXPECT_EQ(handle.handle(), -1);
}

TEST_F(FileHandleTest, Destructor_AlreadyClosedFd_LogsAndDoesNotCrash)
{
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg)
    int raw = open(file.c_str(), O_RDONLY);
    ASSERT_GE(raw, 0);
    ASSERT_EQ(close(raw), 0);
    // close() inside the destructor fails with EBADF and is only logged.
    EXPECT_NO_FATAL_FAILURE({ FileHandle handle(raw); });
}

TEST_F(FileHandleTest, MoveConstructor_TransfersOwnership)
{
    FileHandle first(file);
    const int fd = first.handle();

    FileHandle second(std::move(first));

    EXPECT_EQ(second.handle(), fd);
    // NOLINTNEXTLINE(bugprone-use-after-move,clang-analyzer-cplusplus.Move)
    EXPECT_EQ(first.handle(), -1);
    EXPECT_TRUE(fdIsOpen(fd));
}

TEST_F(FileHandleTest, MoveAssignment_TransfersOwnership)
{
    FileHandle source(file);
    const int fd = source.handle();
    FileHandle target(-1);

    target = std::move(source);

    EXPECT_EQ(target.handle(), fd);
    // NOLINTNEXTLINE(bugprone-use-after-move,clang-analyzer-cplusplus.Move)
    EXPECT_EQ(source.handle(), -1);
}

TEST_F(FileHandleTest, MoveAssignment_OntoOpenHandle_PreviousFdNotClosed)
{
    // Documents pre-scan finding #10: the previous descriptor is leaked.
    FileHandle source(file);
    FileHandle target(file);
    const int oldFd = target.handle();

    target = std::move(source);

    EXPECT_TRUE(fdIsOpen(oldFd));
    close(oldFd);
}

} // namespace
