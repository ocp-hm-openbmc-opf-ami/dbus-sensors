#include "DeviceMgmt.hpp"
#include "Utils.hpp"

#include <boost/container/flat_map.hpp>

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace
{

// An I2C bus number that never exists, so every sysfs probe fails
// deterministically (no device present, new_device cannot be opened).
constexpr uint64_t absentBus = 9999;

const I2CDeviceTypeMap testTypes = {
    {"TMP75", I2CDeviceType{"tmp75", true}},
    {"EEPROM", I2CDeviceType{"eeprom", false}},
};

SensorBaseConfigMap makeConfig(const std::string& type, uint64_t bus,
                               uint64_t addr)
{
    return {{"Type", type}, {"Bus", bus}, {"Address", addr}};
}

// Minimal sensor type for instantiateDevices<T>().
struct FakeSensor
{
    bool active = false;
    std::shared_ptr<I2CDevice> device;

    bool isActive() const
    {
        return active;
    }

    std::shared_ptr<I2CDevice> getI2CDevice() const
    {
        return device;
    }
};

using SensorMap =
    boost::container::flat_map<std::string, std::shared_ptr<FakeSensor>>;

TEST(DeviceMgmtTest, Comparator_CaseInsensitive_OrdersIgnoringCase)
{
    I2CDeviceComparator cmp;
    EXPECT_TRUE(cmp("abc", "ABD"));
    EXPECT_FALSE(cmp("ABC", "abc"));
    EXPECT_FALSE(cmp("abc", "ABC"));
}

TEST(DeviceMgmtTest, TypeMap_LookupDifferentCase_Found)
{
    EXPECT_NE(testTypes.find("tmp75"), testTypes.end());
    EXPECT_NE(testTypes.find("Eeprom"), testTypes.end());
}

TEST(DeviceMgmtTest, GetI2CDeviceParams_ValidConfig_ReturnsParams)
{
    auto params =
        getI2CDeviceParams(testTypes, makeConfig("TMP75", absentBus, 0x48));

    ASSERT_TRUE(params.has_value());
    EXPECT_EQ(params->bus, absentBus);
    EXPECT_EQ(params->address, 0x48U);
    EXPECT_STREQ(params->type->name, "tmp75");
    EXPECT_TRUE(params->type->createsHWMon);
}

TEST(DeviceMgmtTest, GetI2CDeviceParams_MissingKeys_ReturnsNullopt)
{
    SensorBaseConfigMap noType{{"Bus", uint64_t{1}}, {"Address", uint64_t{2}}};
    SensorBaseConfigMap noBus{{"Type", std::string("TMP75")},
                              {"Address", uint64_t{2}}};
    SensorBaseConfigMap noAddr{{"Type", std::string("TMP75")},
                               {"Bus", uint64_t{1}}};

    EXPECT_FALSE(getI2CDeviceParams(testTypes, noType).has_value());
    EXPECT_FALSE(getI2CDeviceParams(testTypes, noBus).has_value());
    EXPECT_FALSE(getI2CDeviceParams(testTypes, noAddr).has_value());
}

TEST(DeviceMgmtTest, GetI2CDeviceParams_WrongVariantTypes_ReturnsNullopt)
{
    SensorBaseConfigMap intBus{{"Type", std::string("TMP75")},
                               {"Bus", int64_t{1}},
                               {"Address", uint64_t{2}}};
    SensorBaseConfigMap stringAddr{{"Type", std::string("TMP75")},
                                   {"Bus", uint64_t{1}},
                                   {"Address", std::string("0x48")}};
    SensorBaseConfigMap numericType{
        {"Type", uint64_t{1}}, {"Bus", uint64_t{1}}, {"Address", uint64_t{2}}};

    EXPECT_FALSE(getI2CDeviceParams(testTypes, intBus).has_value());
    EXPECT_FALSE(getI2CDeviceParams(testTypes, stringAddr).has_value());
    EXPECT_FALSE(getI2CDeviceParams(testTypes, numericType).has_value());
}

TEST(DeviceMgmtTest, GetI2CDeviceParams_UnknownType_ReturnsNullopt)
{
    EXPECT_FALSE(
        getI2CDeviceParams(testTypes, makeConfig("Unknown", 1, 2)).has_value());
}

TEST(DeviceMgmtTest, DevicePresent_AbsentBus_ReturnsFalse)
{
    I2CDeviceParams hwmon(testTypes.at("TMP75"), absentBus, 0x48);
    I2CDeviceParams plain(testTypes.at("EEPROM"), absentBus, 0x50);

    EXPECT_FALSE(hwmon.devicePresent());
    EXPECT_FALSE(plain.devicePresent());
}

TEST(DeviceMgmtTest, DeviceStatic_AbsentDevice_ReturnsFalse)
{
    I2CDeviceParams params(testTypes.at("EEPROM"), absentBus, 0x50);
    EXPECT_FALSE(params.deviceStatic());
}

TEST(DeviceMgmtTest, I2CDevice_CannotCreate_ThrowsRuntimeError)
{
    I2CDeviceParams params(testTypes.at("TMP75"), absentBus, 0x48);
    EXPECT_THROW(I2CDevice device(params), std::runtime_error);
}

TEST(DeviceMgmtTest, SensorNameFind_SpacesAndUnderscores_Equivalent)
{
    EXPECT_EQ(sensorNameFind("CPU_1 Temp", "1_Temp"), 4U);
    EXPECT_EQ(sensorNameFind("CPU 1 Temp", "CPU_1"), 0U);
    EXPECT_EQ(sensorNameFind("CPU 1 Temp", "DIMM"), std::string::npos);
}

TEST(DeviceMgmtTest, InstantiateDevices_EmptyConfig_ReturnsEmpty)
{
    ManagedObjectType configs;
    SensorMap sensors;
    EXPECT_TRUE(instantiateDevices(configs, sensors, testTypes).empty());
}

TEST(DeviceMgmtTest, InstantiateDevices_MissingOrBadName_Skipped)
{
    ManagedObjectType configs;
    configs[sdbusplus::message::object_path("/a")]["Iface"] =
        makeConfig("TMP75", absentBus, 0x48);
    auto withNumericName = makeConfig("TMP75", absentBus, 0x49);
    withNumericName["Name"] = uint64_t{5};
    configs[sdbusplus::message::object_path("/b")]["Iface"] = withNumericName;
    SensorMap sensors;

    EXPECT_TRUE(instantiateDevices(configs, sensors, testTypes).empty());
}

TEST(DeviceMgmtTest, InstantiateDevices_ActiveSensor_ReusesExistingDevice)
{
    ManagedObjectType configs;
    auto cfg = makeConfig("TMP75", absentBus, 0x48);
    cfg["Name"] = std::string("Inlet Temp");
    configs[sdbusplus::message::object_path("/inlet")]["Iface"] = cfg;

    auto sensor = std::make_shared<FakeSensor>();
    sensor->active = true;
    SensorMap sensors{{"Inlet_Temp", sensor}};

    auto devices = instantiateDevices(configs, sensors, testTypes);

    ASSERT_EQ(devices.size(), 1U);
    EXPECT_EQ(devices.begin()->first, "/inlet");
    EXPECT_FALSE(devices.begin()->second.second);
}

TEST(DeviceMgmtTest, InstantiateDevices_InactiveSensorCreateFails_NotAdded)
{
    ManagedObjectType configs;
    auto cfg = makeConfig("TMP75", absentBus, 0x48);
    cfg["Name"] = std::string("Inlet Temp");
    configs[sdbusplus::message::object_path("/inlet")]["Iface"] = cfg;

    auto sensor = std::make_shared<FakeSensor>();
    SensorMap sensors{{"Other", sensor}, {"Inlet_Temp", sensor}};

    // The device cannot be created on an absent bus; the runtime_error is
    // swallowed and the device is not reported.
    EXPECT_TRUE(instantiateDevices(configs, sensors, testTypes).empty());
}

TEST(DeviceMgmtTest, InstantiateDevices_UnknownType_NotAdded)
{
    ManagedObjectType configs;
    auto cfg = makeConfig("Unknown", absentBus, 0x48);
    cfg["Name"] = std::string("Inlet Temp");
    configs[sdbusplus::message::object_path("/inlet")]["Iface"] = cfg;
    SensorMap sensors;

    EXPECT_TRUE(instantiateDevices(configs, sensors, testTypes).empty());
}

TEST(DeviceMgmtTest, InstantiateDevices_PowerStateOnWithoutMatch_Throws)
{
    // readingStateGood() throws while the power match is not set up.
    ManagedObjectType configs;
    auto cfg = makeConfig("TMP75", absentBus, 0x48);
    cfg["Name"] = std::string("Inlet Temp");
    cfg["PowerState"] = std::string("On");
    configs[sdbusplus::message::object_path("/inlet")]["Iface"] = cfg;
    SensorMap sensors;

    EXPECT_THROW(instantiateDevices(configs, sensors, testTypes),
                 std::runtime_error);
}

} // namespace
