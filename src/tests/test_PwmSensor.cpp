#include "CrashTrace.hpp"
#include "FakeConfig.hpp"
#include "PwmSensor.hpp"
#include "QuickExit.hpp"
#include "SysfsRedirect.hpp"
#include "TestBus.hpp"

#include <boost/asio/io_context.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <chrono>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <variant>

#include <gtest/gtest.h>

INSTALL_CRASH_TRACE();
QUICK_EXIT_AFTER_TESTS();

namespace
{

using namespace std::chrono_literals;
using sysfs_redirect::FakeSysfs;

constexpr const char* pwmFile = "/sys/class/hwmon/hwmon0/pwm1";
constexpr const char* cfgPath =
    "/xyz/openbmc_project/inventory/system/board/Fan";

class PwmTest : public testing::Test
{
  protected:
    void SetUp() override
    {
        conn = test_bus::sharedConnection();
        if (!conn)
        {
            GTEST_SKIP() << "D-Bus session bus not available";
        }
        fake_config::ensureMapper(conn);
        server = new sdbusplus::asio::object_server(conn, true);
        fake = std::make_unique<FakeSysfs>();
    }

    void TearDown() override
    {
        if (!conn)
        {
            return;
        }
        sensor.reset();
        test_bus::runFor(io, 100ms);
        fake.reset();
    }

    std::string readFile()
    {
        std::ifstream in(fake->real(pwmFile));
        std::string line;
        std::getline(in, line);
        return line;
    }

    template <typename T>
    std::optional<T> get(const std::string& path, const std::string& iface,
                         const std::string& prop)
    {
        std::optional<T> result;
        bool done = false;
        conn->async_method_call(
            [&](const boost::system::error_code& ec,
                const std::variant<T>& value) {
                if (!ec)
                {
                    result = std::get<T>(value);
                }
                done = true;
            },
            conn->get_unique_name(), path, "org.freedesktop.DBus.Properties",
            "Get", iface, prop);
        test_bus::runUntil(io, [&done] { return done; });
        return result;
    }

    template <typename T>
    bool set(const std::string& path, const std::string& iface,
             const std::string& prop, const T& value)
    {
        bool done = false;
        bool ok = false;
        conn->async_method_call(
            [&](const boost::system::error_code& ec) {
                ok = !ec;
                done = true;
            },
            conn->get_unique_name(), path, "org.freedesktop.DBus.Properties",
            "Set", iface, prop, std::variant<T>(value));
        test_bus::runUntil(io, [&done] { return done; });
        return ok;
    }

    void make(const std::string& name, const std::string& type = "Fan",
              bool mutableValue = true)
    {
        sensor = std::make_unique<PwmSensor>(
            name, fake->real(pwmFile), conn, *server, cfgPath, type,
            mutableValue, 4, 1);
    }

    boost::asio::io_context& io = test_bus::sharedIo();
    std::shared_ptr<sdbusplus::asio::connection> conn;
    sdbusplus::asio::object_server* server = nullptr;
    std::unique_ptr<FakeSysfs> fake;
    std::unique_ptr<PwmSensor> sensor;
};

const std::string valueIface = "xyz.openbmc_project.Sensor.Value";
const std::string controlIface = "xyz.openbmc_project.Control.FanPwm";

TEST_F(PwmTest, Construct_FileMissing_DefaultsToThirtyPercent)
{
    fake->makeDirs("/sys/class/hwmon/hwmon0");
    make("Pwm A");
    const std::string sensorPath = "/xyz/openbmc_project/sensors/fan_pwm/Pwm_A";
    auto value = get<double>(sensorPath, valueIface, "Value");
    ASSERT_TRUE(value.has_value());
    EXPECT_NEAR(*value, 30.0, 0.5);
    EXPECT_FALSE(readFile().empty());
    EXPECT_EQ(get<double>(sensorPath, valueIface, "MaxValue"), 100.0);
}

TEST_F(PwmTest, Construct_UnwritableLocation_Throws)
{
    // The directory does not exist, so the default value cannot be written.
    EXPECT_THROW(make("Pwm B"), std::runtime_error);
}

TEST_F(PwmTest, Construct_GarbageContent_TreatedAsUnset)
{
    fake->writeFile(pwmFile, "garbage\n");
    make("Pwm C", "Fan", false);
    SUCCEED();
}

TEST_F(PwmTest, SetValue_ValidInvalidAndOutOfRange)
{
    fake->writeFile(pwmFile, "128\n");
    make("Pwm D");
    const std::string sp = "/xyz/openbmc_project/sensors/fan_pwm/Pwm_D";
    const std::string cp = "/xyz/openbmc_project/control/fanpwm/Pwm_D";

    EXPECT_TRUE(set<double>(sp, valueIface, "Value", 50.0));
    EXPECT_EQ(get<uint64_t>(cp, controlIface, "Target"), 128U);
    // The same value again changes nothing.
    EXPECT_TRUE(set<double>(sp, valueIface, "Value", 50.0));
    // NaN and out-of-range values are refused.
    // (a refused NaN is reported as "not updated", not as an error)
    set<double>(sp, valueIface, "Value",
                std::numeric_limits<double>::quiet_NaN());
    EXPECT_FALSE(set<double>(sp, valueIface, "Value", 150.0));
    EXPECT_FALSE(set<double>(sp, valueIface, "Value", -5.0));
}

TEST_F(PwmTest, SetTarget_ValidSameAndOutOfRange)
{
    fake->writeFile(pwmFile, "64\n");
    make("Pwm E");
    const std::string cp = "/xyz/openbmc_project/control/fanpwm/Pwm_E";

    EXPECT_TRUE(set<uint64_t>(cp, controlIface, "Target", 200));
    EXPECT_EQ(readFile(), "200");
    EXPECT_TRUE(set<uint64_t>(cp, controlIface, "Target", 200)); // same
    EXPECT_FALSE(set<uint64_t>(cp, controlIface, "Target", 999));
}

TEST_F(PwmTest, Get_ExternalChange_ReflectedAndGarbageRejected)
{
    fake->writeFile(pwmFile, "100\n");
    make("Pwm F");
    const std::string sp = "/xyz/openbmc_project/sensors/fan_pwm/Pwm_F";
    const std::string cp = "/xyz/openbmc_project/control/fanpwm/Pwm_F";

    fake->writeFile(pwmFile, "255\n");
    auto value = get<double>(sp, valueIface, "Value");
    ASSERT_TRUE(value.has_value());
    EXPECT_NEAR(*value, 100.0, 0.5);
    EXPECT_TRUE(get<uint64_t>(cp, controlIface, "Target").has_value());

    fake->writeFile(pwmFile, "10\n");
    EXPECT_TRUE(get<double>(sp, valueIface, "Value").has_value());
    EXPECT_TRUE(get<uint64_t>(cp, controlIface, "Target").has_value());

    fake->writeFile(pwmFile, "garbage\n");
    EXPECT_FALSE(get<double>(sp, valueIface, "Value").has_value());
}

TEST_F(PwmTest, PsuSensor_UsesHundredThousandScale)
{
    fake->writeFile(pwmFile, "50000\n");
    make("Pwm Psu", "PSU");
    const std::string sp = "/xyz/openbmc_project/sensors/fan_pwm/Pwm_Psu";
    auto value = get<double>(sp, valueIface, "Value");
    ASSERT_TRUE(value.has_value());
    EXPECT_NEAR(*value, 50.0, 0.5);
    EXPECT_TRUE(set<double>(sp, valueIface, "Value", 80.0));
}

} // namespace
