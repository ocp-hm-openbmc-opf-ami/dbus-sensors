#include "SensorPaths.hpp"

#include <string>

#include <gtest/gtest.h>

namespace
{

TEST(SensorPathsTest, GetPathForUnits_ShortUnitName_ReturnsPath)
{
    EXPECT_EQ(sensor_paths::getPathForUnits("DegreesC"), "temperature");
    EXPECT_EQ(sensor_paths::getPathForUnits("RPMS"), "fan_tach");
    EXPECT_EQ(sensor_paths::getPathForUnits("PercentRH"), "humidity");
}

TEST(SensorPathsTest, GetPathForUnits_FullUnitName_ReturnsPath)
{
    EXPECT_EQ(sensor_paths::getPathForUnits(sensor_paths::unitVolts),
              "voltage");
    EXPECT_EQ(sensor_paths::getPathForUnits(sensor_paths::unitWatts), "power");
}

TEST(SensorPathsTest, GetPathForUnits_AllUnitsMapped_ReturnsEmUnitName)
{
    for (const auto& unit : sensor_paths::unitsMap)
    {
        EXPECT_EQ(sensor_paths::getPathForUnits(std::string(unit.dbusUnitName)),
                  unit.emUnitName);
    }
}

TEST(SensorPathsTest, GetPathForUnits_UnknownUnit_ReturnsEmpty)
{
    EXPECT_EQ(sensor_paths::getPathForUnits("Furlongs"), "");
    EXPECT_EQ(sensor_paths::getPathForUnits(""), "");
    // Matching is case sensitive.
    EXPECT_EQ(sensor_paths::getPathForUnits("degreesc"), "");
}

TEST(SensorPathsTest, ConvertToFullUnits_KnownUnit_ReturnsDbusUnit)
{
    EXPECT_EQ(sensor_paths::convertToFullUnits("Amperes"),
              sensor_paths::unitAmperes);
    EXPECT_EQ(sensor_paths::convertToFullUnits("CFM"), sensor_paths::unitCFM);
}

TEST(SensorPathsTest, ConvertToFullUnits_FullNameOrUnknown_ReturnsEmpty)
{
    // Only the short unit name is accepted as input.
    EXPECT_EQ(sensor_paths::convertToFullUnits(sensor_paths::unitJoules), "");
    EXPECT_EQ(sensor_paths::convertToFullUnits("Unknown"), "");
}

TEST(SensorPathsTest, EscapePathForDbus_IllegalCharacters_ReplacedByUnderscore)
{
    EXPECT_EQ(sensor_paths::escapePathForDbus("CPU 1 Temp"), "CPU_1_Temp");
    EXPECT_EQ(sensor_paths::escapePathForDbus("a-b.c"), "a_b_c");
    // A run of illegal characters collapses to a single underscore.
    EXPECT_EQ(sensor_paths::escapePathForDbus("a - b"), "a_b");
}

TEST(SensorPathsTest, EscapePathForDbus_LegalCharacters_Unchanged)
{
    EXPECT_EQ(sensor_paths::escapePathForDbus("Valid_Name09"), "Valid_Name09");
    // '/' is preserved (pre-scan finding #35).
    EXPECT_EQ(sensor_paths::escapePathForDbus("a/b"), "a/b");
    EXPECT_EQ(sensor_paths::escapePathForDbus(""), "");
}

TEST(SensorPathsTest, EscapePathForDbus_TraversalInput_DotsEscaped)
{
    EXPECT_EQ(sensor_paths::escapePathForDbus("../x"), "_/x");
}

} // namespace
