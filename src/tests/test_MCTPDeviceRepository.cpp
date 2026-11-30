#include "MCTPDeviceRepository.hpp"
#include "MCTPEndpoint.hpp"

#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <system_error>
#include <utility>

#include <gtest/gtest.h>

namespace
{

class FakeDevice : public MCTPDevice
{
  public:
    explicit FakeDevice(std::string name) : name(std::move(name)) {}

    void setup(std::function<void(const std::error_code&,
                                  const std::shared_ptr<MCTPEndpoint>&)>&&
                   added) override
    {
        added({}, {});
    }

    void remove() override {}

    std::string describe() const override
    {
        return name;
    }

    std::size_t id() const override
    {
        return std::hash<std::string>{}(name);
    }

  private:
    std::string name;
};

class MCTPDeviceRepositoryTest : public testing::Test
{
  protected:
    MCTPDeviceRepository repo;
    std::shared_ptr<MCTPDevice> devA = std::make_shared<FakeDevice>("a");
    std::shared_ptr<MCTPDevice> devB = std::make_shared<FakeDevice>("b");
};

TEST_F(MCTPDeviceRepositoryTest, Add_NewDevice_Lookups)
{
    repo.add("/inv/a", devA);

    EXPECT_TRUE(repo.contains(devA));
    EXPECT_FALSE(repo.contains(devB));
    EXPECT_EQ(repo.inventoryFor(devA), "/inv/a");
    EXPECT_FALSE(repo.inventoryFor(devB).has_value());
    EXPECT_EQ(repo.deviceFor("/inv/a"), devA);
    EXPECT_EQ(repo.deviceFor("/inv/missing"), nullptr);
}

TEST_F(MCTPDeviceRepositoryTest, Add_SameDeviceTwice_Idempotent)
{
    repo.add("/inv/a", devA);
    EXPECT_NO_THROW(repo.add("/inv/a", devA));
}

TEST_F(MCTPDeviceRepositoryTest, Add_DifferentDeviceSamePath_Throws)
{
    repo.add("/inv/a", devA);
    try
    {
        repo.add("/inv/a", devB);
        FAIL() << "expected std::system_error";
    }
    catch (const std::system_error& e)
    {
        EXPECT_EQ(e.code(), std::errc::device_or_resource_busy);
    }
    EXPECT_EQ(repo.deviceFor("/inv/a"), devA);
}

TEST_F(MCTPDeviceRepositoryTest, Remove_KnownAndUnknownDevice)
{
    repo.add("/inv/a", devA);

    repo.remove(devA);
    EXPECT_FALSE(repo.contains(devA));

    try
    {
        repo.remove(devB);
        FAIL() << "expected std::system_error";
    }
    catch (const std::system_error& e)
    {
        EXPECT_EQ(e.code(), std::errc::no_such_device);
    }
}

TEST_F(MCTPDeviceRepositoryTest, Iteration_VisitsAllEntries)
{
    repo.add("/inv/a", devA);
    repo.add("/inv/b", devB);

    size_t count = 0;
    for (const auto& [path, dev] : repo)
    {
        EXPECT_EQ(repo.deviceFor(path), dev);
        ++count;
    }
    EXPECT_EQ(count, 2U);
}

TEST_F(MCTPDeviceRepositoryTest, SameDeviceTwoPaths_RemoveDropsOneEntry)
{
    // Pre-scan finding #49: one device may be stored under several paths.
    repo.add("/inv/a", devA);
    repo.add("/inv/a2", devA);

    repo.remove(devA);

    EXPECT_TRUE(repo.contains(devA));
}

} // namespace
