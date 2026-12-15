#include "Utils.hpp"

#include <phosphor-logging/lg2.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <new>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

class TestUtils : public testing::Test
{
  public:
    std::string testDir;
    std::filesystem::path hwmonDir;
    std::filesystem::path peciDir;
    TestUtils()
    {
        // Create test environment
        auto dir = std::to_array("./testDirXXXXXX");
        testDir = mkdtemp(dir.data());

        if (testDir.empty())
        {
            throw std::bad_alloc();
        }
        hwmonDir = std::filesystem::path(testDir) / "hwmon";
        std::filesystem::create_directory(hwmonDir);
        auto hwmon10 = hwmonDir / "hwmon10";
        std::filesystem::create_directory(hwmonDir / "hwmon10");
        {
            std::ofstream temp1Input{hwmon10 / "temp1_input"};
            std::ofstream temp1Min{hwmon10 / "temp1_min"};
            std::ofstream temp1Max{hwmon10 / "temp1_max"};
            std::ofstream temp2Input{hwmon10 / "temp2_input"};
        }
        createPECIDir();
    }

    ~TestUtils() override
    {
        std::filesystem::remove_all(testDir);
    }

    TestUtils(const TestUtils&) = delete;
    TestUtils(TestUtils&&) = delete;
    TestUtils& operator=(const TestUtils&) = delete;
    TestUtils& operator=(TestUtils&&) = delete;

    void createPECIDir()
    {
        peciDir = std::filesystem::path(testDir) / "peci";
        auto peci0 = peciDir /
                     "peci-0/device/0-30/peci-cputemp.0/hwmon/hwmon25";
        std::filesystem::create_directories(peci0);
        {
            std::ofstream temp0Input{peci0 / "temp0_input"};
            std::ofstream temp1Input{peci0 / "temp1_input"};
            std::ofstream temp2Input{peci0 / "temp2_input"};
            std::ofstream name{peci0 / "name"};
        }
        auto devDir = peciDir / "peci-0/peci_dev/peci-0";
        std::filesystem::create_directories(devDir);
        std::filesystem::create_directory_symlink("../../../peci-0",
                                                  devDir / "device");
        std::filesystem::create_directory_symlink("device/0-30",
                                                  peciDir / "peci-0/0-30");

        // Let's keep this for debugging purpose
        for (auto p = std::filesystem::recursive_directory_iterator(
                 peciDir,
                 std::filesystem::directory_options::follow_directory_symlink);
             p != std::filesystem::recursive_directory_iterator(); ++p)
        {
            std::string path = p->path().string();
            lg2::info("{PATH}", "PATH", path);
            if (p.depth() >= 6)
            {
                p.disable_recursion_pending();
            }
        }
    }
};

TEST_F(TestUtils, findFiles_non_exist)
{
    std::vector<std::filesystem::path> foundPaths;
    auto ret = findFiles("non-exist", "", foundPaths);

    EXPECT_FALSE(ret);
    EXPECT_TRUE(foundPaths.empty());
}

TEST_F(TestUtils, findFiles_in_hwmon_no_match)
{
    std::vector<std::filesystem::path> foundPaths;
    auto ret = findFiles(hwmonDir, R"(in\d+_input)", foundPaths);

    EXPECT_TRUE(ret);
    EXPECT_EQ(foundPaths.size(), 0U);
}

TEST_F(TestUtils, findFiles_in_hwmon_match)
{
    std::vector<std::filesystem::path> foundPaths;
    auto ret = findFiles(hwmonDir, R"(temp\d+_input)", foundPaths);

    EXPECT_TRUE(ret);
    EXPECT_EQ(foundPaths.size(), 2U);
}

TEST_F(TestUtils, findFiles_in_peci_no_match)
{
    std::vector<std::filesystem::path> foundPaths;
    auto ret =
        findFiles(peciDir, R"(peci-\d+/\d+-.+/peci-.+/hwmon/hwmon\d+/aaa$)",
                  foundPaths, 6);

    EXPECT_TRUE(ret);
    EXPECT_TRUE(foundPaths.empty());
}

TEST_F(TestUtils, findFiles_in_peci_match)
{
    std::vector<std::filesystem::path> foundPaths;
    auto ret =
        findFiles(peciDir, R"(peci-\d+/\d+-.+/peci-.+/hwmon/hwmon\d+/name$)",
                  foundPaths, 6);
    EXPECT_TRUE(ret);
    EXPECT_EQ(foundPaths.size(), 1U);

    foundPaths.clear();

    ret = findFiles(peciDir,
                    R"(peci-\d+/\d+-.+/peci-.+/hwmon/hwmon\d+/temp\d+_input)",
                    foundPaths, 6);
    EXPECT_TRUE(ret);
    EXPECT_EQ(foundPaths.size(), 3U);
}

TEST_F(TestUtils, findFiles_hwmonPath_end_with_slash)
{
    std::string p = hwmonDir.string() + "/";
    std::vector<std::filesystem::path> foundPaths;
    auto ret = findFiles(p, R"(temp\d+_input)", foundPaths);

    EXPECT_TRUE(ret);
    EXPECT_EQ(foundPaths.size(), 2U);
}

TEST_F(TestUtils, findFiles_peciPath_end_with_slash)
{
    std::string p = peciDir.string() + "/";
    std::vector<std::filesystem::path> foundPaths;
    auto ret =
        findFiles(p, R"(peci-\d+/\d+-.+/peci-.+/hwmon/hwmon\d+/temp\d+_input)",
                  foundPaths, 6);

    EXPECT_TRUE(ret);
    EXPECT_EQ(foundPaths.size(), 3U);
}

TEST_F(TestUtils, findFiles_in_sub_peci_match)
{
    std::vector<std::filesystem::path> foundPaths;
    auto ret =
        findFiles(peciDir / "peci-0", R"(\d+-.+/peci-.+/hwmon/hwmon\d+/name$)",
                  foundPaths, 5);
    EXPECT_TRUE(ret);
    EXPECT_EQ(foundPaths.size(), 1U);

    foundPaths.clear();

    ret = findFiles(peciDir / "peci-0",
                    R"(\d+-.+/peci-.+/hwmon/hwmon\d+/temp\d+_input)",
                    foundPaths, 5);
    EXPECT_TRUE(ret);
    EXPECT_EQ(foundPaths.size(), 3U);
}

TEST(GetDeviceBusAddrTest, DevNameInvalid)
{
    size_t bus = 0;
    size_t addr = 0;
    std::string devName;

    auto ret = getDeviceBusAddr(devName, bus, addr);
    EXPECT_FALSE(ret);

    devName = "NoHyphen";
    ret = getDeviceBusAddr(devName, bus, addr);
    EXPECT_FALSE(ret);

    devName = "pwm-fan";
    ret = getDeviceBusAddr(devName, bus, addr);
    EXPECT_FALSE(ret);
}

TEST(GetDeviceBusAddrTest, BusInvalid)
{
    size_t bus = 0;
    size_t addr = 0;
    std::string devName = "FF-00FF";

    auto ret = getDeviceBusAddr(devName, bus, addr);
    EXPECT_FALSE(ret);
}

TEST(GetDeviceBusAddrTest, AddrInvalid)
{
    size_t bus = 0;
    size_t addr = 0;
    std::string devName = "12-fan";

    auto ret = getDeviceBusAddr(devName, bus, addr);
    EXPECT_FALSE(ret);
}

TEST(GetDeviceBusAddrTest, I3CBusAddrValid)
{
    uint64_t bus = 0;
    uint64_t provisionedId = 0;
    std::string devName = "0-22400000001";

    auto ret = getDeviceBusAddr(devName, bus, provisionedId);
    EXPECT_TRUE(ret);
    EXPECT_EQ(bus, 0U);
    EXPECT_EQ(provisionedId, 0x22400000001U);
}

TEST(GetDeviceBusAddrTest, AllValid)
{
    size_t bus = 0;
    size_t addr = 0;
    std::string devName = "12-00af";

    auto ret = getDeviceBusAddr(devName, bus, addr);
    EXPECT_TRUE(ret);
    EXPECT_EQ(bus, 12U);
    EXPECT_EQ(addr, 0xafU);
}

// Defined in Utils.cpp with external linkage but not declared in a header.
std::optional<std::string> findContainingChassis(std::string_view configParent,
                                                 const GetSubTreeType& subtree);
void setInventoryAssociation(
    const std::weak_ptr<sdbusplus::asio::dbus_interface>& weakRef,
    const std::string& inventoryPath, const std::string& chassisPath);

namespace
{

class UtilsFileTest : public testing::Test
{
  protected:
    UtilsFileTest()
    {
        auto tmpl = std::to_array("/tmp/utilsFileXXXXXX");
        dir = mkdtemp(tmpl.data());
    }

    ~UtilsFileTest() override
    {
        std::filesystem::remove_all(dir);
    }

    UtilsFileTest(const UtilsFileTest&) = delete;
    UtilsFileTest(UtilsFileTest&&) = delete;
    UtilsFileTest& operator=(const UtilsFileTest&) = delete;
    UtilsFileTest& operator=(UtilsFileTest&&) = delete;

    std::string writeFile(const std::string& name, const std::string& content)
    {
        auto path = dir / name;
        std::ofstream out(path);
        out << content;
        return path.string();
    }

    std::filesystem::path dir;
};

TEST(UtilsTest, EscapeName_Spaces_ReplacedByUnderscore)
{
    EXPECT_EQ(escapeName("CPU 1 Temp"), "CPU_1_Temp");
    EXPECT_EQ(escapeName("NoSpaces"), "NoSpaces");
    EXPECT_EQ(escapeName(""), "");
}

TEST(UtilsTest, ConfigInterfaceName_Type_PrefixedWithConfiguration)
{
    EXPECT_EQ(configInterfaceName("TMP75"),
              "xyz.openbmc_project.Configuration.TMP75");
}

TEST(UtilsTest, LoadVariant_SupportedTypes_Converted)
{
    SensorBaseConfigMap data{
        {"Scale", 2.5}, {"Index", uint64_t{3}}, {"Name", std::string("fan")}};

    EXPECT_DOUBLE_EQ(loadVariant<double>(data, "Scale"), 2.5);
    EXPECT_EQ(loadVariant<unsigned int>(data, "Index"), 3U);
    EXPECT_EQ(loadVariant<std::string>(data, "Name"), "fan");
    EXPECT_EQ(loadVariant<std::string>(data, "Index"), "3");
}

TEST(UtilsTest, LoadVariant_FixedWidthUnsigned_Converted)
{
    SensorBaseConfigMap data{{"Bus", uint64_t{7}}, {"Addr", 72.0}};

    EXPECT_EQ(loadVariant<uint8_t>(data, "Bus"), 7U);
    EXPECT_EQ(loadVariant<uint16_t>(data, "Addr"), 72U);
    EXPECT_EQ(loadVariant<uint64_t>(data, "Bus"), 7U);
    EXPECT_THROW(loadVariant<uint8_t>(data, "Missing"), std::invalid_argument);
    EXPECT_THROW(loadVariant<uint16_t>(data, "Missing"), std::invalid_argument);
    EXPECT_THROW(loadVariant<uint64_t>(data, "Missing"), std::invalid_argument);
    EXPECT_THROW(loadVariant<std::string>(data, "Missing"),
                 std::invalid_argument);
}

TEST(UtilsTest, LoadVariant_MissingKey_ThrowsInvalidArgument)
{
    SensorBaseConfigMap data;
    EXPECT_THROW(loadVariant<double>(data, "Missing"), std::invalid_argument);
}

TEST(UtilsTest, LoadVariant_WrongType_ThrowsInvalidArgument)
{
    SensorBaseConfigMap data{{"Scale", std::string("x")}};
    EXPECT_THROW(loadVariant<double>(data, "Scale"), std::invalid_argument);
}

TEST(UtilsTest, SetReadState_KnownStrings_Mapped)
{
    PowerState state = PowerState::always;
    setReadState("On", state);
    EXPECT_EQ(state, PowerState::on);
    setReadState("BiosPost", state);
    EXPECT_EQ(state, PowerState::biosPost);
    setReadState("ChassisOn", state);
    EXPECT_EQ(state, PowerState::chassisOn);
    setReadState("Always", state);
    EXPECT_EQ(state, PowerState::always);
}

TEST(UtilsTest, SetReadState_UnknownString_Unchanged)
{
    PowerState state = PowerState::on;
    setReadState("on", state);
    EXPECT_EQ(state, PowerState::on);
}

TEST(UtilsTest, GetPowerState_ConfigValues_Mapped)
{
    EXPECT_EQ(getPowerState({}), PowerState::always);
    EXPECT_EQ(getPowerState({{"PowerState", std::string("On")}}),
              PowerState::on);
    // Unknown values fail open to Always (pre-scan finding #23).
    EXPECT_EQ(getPowerState({{"PowerState", std::string("bogus")}}),
              PowerState::always);
}

TEST(UtilsTest, GetPollRate_Values_ValidatedAgainstDefault)
{
    EXPECT_FLOAT_EQ(getPollRate({}, 1.5F), 1.5F);
    EXPECT_FLOAT_EQ(getPollRate({{"PollRate", 0.25}}, 1.5F), 0.25F);
    EXPECT_FLOAT_EQ(getPollRate({{"PollRate", 0.0}}, 1.5F), 1.5F);
    EXPECT_FLOAT_EQ(getPollRate({{"PollRate", -2.0}}, 1.5F), 1.5F);
    EXPECT_FLOAT_EQ(
        getPollRate({{"PollRate", std::numeric_limits<double>::infinity()}},
                    1.5F),
        1.5F);
}

TEST(UtilsTest, GetPollRate_StringValue_ThrowsInvalidArgument)
{
    EXPECT_THROW(getPollRate({{"PollRate", std::string("1.0")}}, 1.0F),
                 std::invalid_argument);
}

TEST_F(UtilsFileTest, OpenAndRead_ExistingFile_ReturnsFirstLine)
{
    auto path = writeFile("label", "first\nsecond\n");
    auto result = openAndRead(path);
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(*result, "first");
}

TEST_F(UtilsFileTest, OpenAndRead_MissingFile_ReturnsNullopt)
{
    EXPECT_FALSE(openAndRead((dir / "missing").string()).has_value());
}

TEST_F(UtilsFileTest, GetFullHwmonFilePath_EmptyPermitSet_ReturnsInputPath)
{
    auto result = getFullHwmonFilePath(dir.string(), "temp1", {});
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(*result, dir.string() + "/temp1_input");
}

TEST_F(UtilsFileTest, GetFullHwmonFilePath_LabelPermitted_ReturnsInputPath)
{
    writeFile("temp2_label", "Die\n");
    auto result = getFullHwmonFilePath(dir.string(), "temp2", {"Die"});
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(*result, dir.string() + "/temp2_input");
}

TEST_F(UtilsFileTest, GetFullHwmonFilePath_NoLabelBaseNamePermitted_Returns)
{
    auto result = getFullHwmonFilePath(dir.string(), "temp3", {"temp3"});
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(*result, dir.string() + "/temp3_input");
}

TEST_F(UtilsFileTest, GetFullHwmonFilePath_NotPermitted_ReturnsNullopt)
{
    writeFile("temp4_label", "Ambient\n");
    EXPECT_FALSE(
        getFullHwmonFilePath(dir.string(), "temp4", {"Die"}).has_value());
}

TEST(UtilsTest, GetPermitSet_LabelsVector_ReturnsSet)
{
    SensorBaseConfigMap cfg{
        {"Labels", std::vector<std::string>{"temp1", "Die", "temp1"}}};
    EXPECT_EQ(getPermitSet(cfg), (std::set<std::string>{"Die", "temp1"}));
}

TEST(UtilsTest, GetPermitSet_MissingOrWrongType_ReturnsEmpty)
{
    EXPECT_TRUE(getPermitSet({}).empty());
    EXPECT_TRUE(getPermitSet({{"Labels", std::string("temp1")}}).empty());
}

TEST(UtilsTest, GetSensorConfiguration_UseEmptyCache_ReturnsTrueEmpty)
{
    // The cache is never populated in this binary, so the connection is not
    // used (pre-scan finding #17).
    ManagedObjectType resp;
    EXPECT_TRUE(getSensorConfiguration("TMP75", nullptr, resp, true));
    EXPECT_TRUE(resp.empty());
}

TEST(UtilsTest, PowerQueries_MatchesNotCreated_ThrowRuntimeError)
{
    EXPECT_THROW(isPowerOn(), std::runtime_error);
    EXPECT_THROW(hasBiosPost(), std::runtime_error);
    EXPECT_THROW(isChassisOn(), std::runtime_error);
}

TEST(UtilsTest, ReadingStateGood_Always_ReturnsTrue)
{
    EXPECT_TRUE(readingStateGood(PowerState::always));
}

TEST(UtilsTest, ReadingStateGood_PowerDependentWithoutMatch_Throws)
{
    EXPECT_THROW(readingStateGood(PowerState::on), std::runtime_error);
    EXPECT_THROW(readingStateGood(PowerState::biosPost), std::runtime_error);
    EXPECT_THROW(readingStateGood(PowerState::chassisOn), std::runtime_error);
}

TEST(UtilsTest, FindLimits_NullData_LimitsUnchanged)
{
    std::pair<double, double> limits{1.0, 2.0};
    findLimits(limits, nullptr);
    EXPECT_DOUBLE_EQ(limits.first, 1.0);
    EXPECT_DOUBLE_EQ(limits.second, 2.0);
}

TEST(UtilsTest, FindLimits_MinAndMax_Replaced)
{
    std::pair<double, double> limits{0.0, 255.0};
    SensorBaseConfiguration data{
        "Iface", {{"MinReading", -10.0}, {"MaxReading", uint64_t{100}}}};
    findLimits(limits, &data);
    EXPECT_DOUBLE_EQ(limits.first, -10.0);
    EXPECT_DOUBLE_EQ(limits.second, 100.0);
}

TEST(UtilsTest, FindLimits_OnlyMax_MinUnchanged)
{
    std::pair<double, double> limits{0.0, 255.0};
    SensorBaseConfiguration data{"Iface", {{"MaxReading", 50.0}}};
    findLimits(limits, &data);
    EXPECT_DOUBLE_EQ(limits.first, 0.0);
    EXPECT_DOUBLE_EQ(limits.second, 50.0);
}

TEST(UtilsTest, AssociationHelpers_NullInterface_NoOp)
{
    std::shared_ptr<sdbusplus::asio::dbus_interface> association;
    EXPECT_NO_THROW(createAssociation(association, "/a/b"));
    EXPECT_NO_THROW(createInventoryAssoc(nullptr, association, "/a/b"));
    EXPECT_NO_THROW(setInventoryAssociation(association, "/a", "/b"));
}

TEST(UtilsTest, FindContainingChassis_ParentInSubtree_ReturnsParent)
{
    GetSubTreeType subtree{
        {"/inv/system/chassis", {{"svc", {"Inventory.Item.Chassis"}}}},
        {"/inv/system/board", {{"svc", {"Inventory.Item.Board"}}}}};
    EXPECT_EQ(findContainingChassis("/inv/system/board", subtree),
              "/inv/system/board");
}

TEST(UtilsTest, FindContainingChassis_ParentAbsent_ReturnsSystemObject)
{
    GetSubTreeType subtree{
        {"/inv/system/board", {{"svc", {"Inventory.Item.Board"}}}},
        {"/inv/system",
         {{"svc", {"xyz.openbmc_project.Inventory.Item.System"}}}}};
    EXPECT_EQ(findContainingChassis("/inv/system/other", subtree),
              "/inv/system");
}

TEST(UtilsTest, FindContainingChassis_NoMatch_ReturnsNullopt)
{
    GetSubTreeType subtree{
        {"/inv/system/board", {{"svc", {"Inventory.Item.Board"}}}}};
    EXPECT_FALSE(findContainingChassis("/inv/other", subtree).has_value());
    EXPECT_FALSE(findContainingChassis("/inv/other", {}).has_value());
}

TEST_F(UtilsFileTest, ReadFile_NumericContent_ScaledValue)
{
    auto path = writeFile("temp1_max", "45000\n");
    auto value = readFile(path, 1000.0);
    ASSERT_TRUE(value.has_value());
    EXPECT_DOUBLE_EQ(*value, 45.0);
}

TEST_F(UtilsFileTest, ReadFile_NonNumericContent_DependsOnNanOk)
{
    auto path = writeFile("temp1_max", "busy\n");
    EXPECT_FALSE(readFile(path, 1.0).has_value());

    auto nanValue = readFile(path, 1.0, true);
    ASSERT_TRUE(nanValue.has_value());
    EXPECT_TRUE(std::isnan(*nanValue));
}

TEST_F(UtilsFileTest, ReadFile_MissingFile_ReturnsNullopt)
{
    EXPECT_FALSE(readFile((dir / "missing").string(), 1.0, true).has_value());
}

TEST_F(UtilsFileTest, ReadFile_TrailingGarbage_PartiallyParsed)
{
    // std::stod accepts a numeric prefix (pre-scan finding #1).
    auto path = writeFile("temp1_max", "12abc\n");
    auto value = readFile(path, 1.0);
    ASSERT_TRUE(value.has_value());
    EXPECT_DOUBLE_EQ(*value, 12.0);
}

TEST_F(UtilsFileTest, ReadFile_OutOfRangeValue_ThrowsOutOfRange)
{
    // Only std::invalid_argument is caught (pre-scan finding #1).
    auto path = writeFile("temp1_max", "1e999\n");
    EXPECT_THROW(readFile(path, 1.0), std::out_of_range);
}

TEST(UtilsTest, SplitFileName_SysfsName_ReturnsParts)
{
    auto parts = splitFileName("/sys/class/hwmon/hwmon1/temp12_input");
    ASSERT_TRUE(parts.has_value());
    EXPECT_EQ(std::get<0>(*parts), "temp");
    EXPECT_EQ(std::get<1>(*parts), "12");
    EXPECT_EQ(std::get<2>(*parts), "input");
}

TEST(UtilsTest, SplitFileName_MalformedNames_ReturnsNullopt)
{
    EXPECT_FALSE(splitFileName("/sys/class/hwmon/").has_value());
    EXPECT_FALSE(splitFileName("1temp_input").has_value());
    EXPECT_FALSE(splitFileName("temp_input").has_value());
    EXPECT_FALSE(splitFileName("temp1").has_value());
}

TEST(UtilsTest, SplitFileName_TrailingUnderscore_EmptyItem)
{
    auto parts = splitFileName("temp1_");
    ASSERT_TRUE(parts.has_value());
    EXPECT_EQ(std::get<2>(*parts), "");
}

TEST(UtilsTest, GetManufacturingMode_NoMatch_ReturnsFalse)
{
    EXPECT_FALSE(getManufacturingMode());
}

TEST(UtilsTest, ToHexStr_Bytes_UppercaseHex)
{
    std::string hex;
    toHexStr({0x00, 0x0a, 0xff}, hex);
    EXPECT_EQ(hex, "000AFF");
    toHexStr({}, hex);
    EXPECT_EQ(hex, "");
}

TEST(UtilsTest, GetSensorConfigurationStruct_Destroyed_InvokesCallback)
{
    bool called = false;
    size_t size = 1;
    {
        auto getter = std::make_shared<GetSensorConfiguration>(
            nullptr, [&called, &size](ManagedObjectType& resp) {
                called = true;
                size = resp.size();
            });
    }
    EXPECT_TRUE(called);
    EXPECT_EQ(size, 0U);
}

TEST(GetDeviceBusAddrTest, OutOfRangeBus_ReturnsFalse)
{
    uint8_t bus = 0;
    uint8_t addr = 0;
    EXPECT_FALSE(getDeviceBusAddr("300-50", bus, addr));
}

TEST(GetDeviceBusAddrTest, OtherIntegerTypes_Parsed)
{
    int intBus = 0;
    int intAddr = 0;
    EXPECT_TRUE(getDeviceBusAddr("3-004c", intBus, intAddr));
    EXPECT_EQ(intBus, 3);
    EXPECT_EQ(intAddr, 0x4c);
    EXPECT_FALSE(getDeviceBusAddr("3", intBus, intAddr));
    EXPECT_FALSE(getDeviceBusAddr("x-4c", intBus, intAddr));
    EXPECT_FALSE(getDeviceBusAddr("3-zz", intBus, intAddr));

    uint16_t smallBus = 0;
    uint16_t smallAddr = 0;
    EXPECT_TRUE(getDeviceBusAddr("12-50", smallBus, smallAddr));
    EXPECT_EQ(smallAddr, 0x50);
    EXPECT_FALSE(getDeviceBusAddr("12", smallBus, smallAddr));
    EXPECT_FALSE(getDeviceBusAddr("q-50", smallBus, smallAddr));
}

TEST(GetDeviceBusAddrTest, HexPrefixAddr_ReturnsFalse)
{
    size_t bus = 0;
    size_t addr = 0;
    EXPECT_FALSE(getDeviceBusAddr("7-0x50", bus, addr));
}

} // namespace
