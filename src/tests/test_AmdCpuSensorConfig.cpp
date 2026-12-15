// Copyright (c) 2026 AMI, A Lattice Company

#include "amd-cpu/AmdCpuSensorConfig.hpp"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

namespace
{

// Mirrors the alternatives Entity Manager can deliver for a property.
using Variant =
    std::variant<std::string, bool, uint8_t, int32_t, uint32_t, int64_t,
                 uint64_t, double, std::vector<std::string>>;

TEST(AmdCpuGetUnsigned, AcceptsAnyIntegerTypeInRange)
{
    EXPECT_EQ(amd_cpu::getUnsigned(Variant{uint8_t{4}}, 255), 4U);
    EXPECT_EQ(amd_cpu::getUnsigned(Variant{int32_t{4}}, 255), 4U);
    EXPECT_EQ(amd_cpu::getUnsigned(Variant{int64_t{4}}, 255), 4U);
    EXPECT_EQ(amd_cpu::getUnsigned(Variant{uint64_t{255}}, 255), 255U);
}

// A mistyped Entity Manager property must be rejected, never thrown.
TEST(AmdCpuGetUnsigned, RejectsMalformedValues)
{
    EXPECT_FALSE(amd_cpu::getUnsigned(Variant{std::string("4")}, 255));
    EXPECT_FALSE(amd_cpu::getUnsigned(Variant{true}, 255));
    EXPECT_FALSE(amd_cpu::getUnsigned(Variant{4.0}, 255));
    EXPECT_FALSE(amd_cpu::getUnsigned(Variant{int32_t{-1}}, 255));
    EXPECT_FALSE(amd_cpu::getUnsigned(Variant{uint64_t{256}}, 255));
    EXPECT_FALSE(
        amd_cpu::getUnsigned(Variant{std::vector<std::string>{"4"}}, 255));
}

TEST(AmdCpuGetNumber, AcceptsNumbersOnly)
{
    EXPECT_EQ(amd_cpu::getNumber(Variant{500.0}), 500.0);
    EXPECT_EQ(amd_cpu::getNumber(Variant{uint8_t{15}}), 15.0);
    EXPECT_EQ(amd_cpu::getNumber(Variant{int32_t{-5}}), -5.0);
    EXPECT_FALSE(amd_cpu::getNumber(Variant{std::string("15")}));
    EXPECT_FALSE(amd_cpu::getNumber(Variant{true}));
}

TEST(AmdCpuGetAddress, IntegerPidIsFormattedAsHex)
{
    EXPECT_EQ(amd_cpu::getAddress(Variant{uint64_t{0x22400001119}}),
              "22400001119");
    EXPECT_EQ(amd_cpu::getAddress(Variant{uint64_t{0xffffffffffffffff}}),
              "ffffffffffffffff");
    EXPECT_EQ(amd_cpu::getAddress(Variant{int64_t{0x118}}), "118");
}

TEST(AmdCpuGetAddress, StringIsNormalized)
{
    EXPECT_EQ(amd_cpu::getAddress(Variant{std::string("0x22400001119")}),
              "22400001119");
    EXPECT_EQ(amd_cpu::getAddress(Variant{std::string("0XABCdef")}), "abcdef");
    EXPECT_EQ(amd_cpu::getAddress(Variant{std::string("118")}), "118");
}

TEST(AmdCpuGetAddress, RejectsUnsafeOrLossyValues)
{
    EXPECT_FALSE(amd_cpu::getAddress(Variant{std::string("")}));
    EXPECT_FALSE(amd_cpu::getAddress(Variant{std::string("0x")}));
    EXPECT_FALSE(amd_cpu::getAddress(Variant{std::string("../etc")}));
    EXPECT_FALSE(amd_cpu::getAddress(Variant{std::string("12/34")}));
    EXPECT_FALSE(amd_cpu::getAddress(Variant{std::string("xyz")}));
    EXPECT_FALSE(
        amd_cpu::getAddress(Variant{std::string("123456789abcdef01")}));
    // A double cannot carry a 64-bit PID without losing low bits.
    EXPECT_FALSE(amd_cpu::getAddress(Variant{2.24e11}));
    EXPECT_FALSE(amd_cpu::getAddress(Variant{int32_t{-3}}));
}

TEST(AmdCpuLabel, AcceptsOnlyTempAndPowerAttributes)
{
    for (const char* label : {"temp1", "temp8", "power1", "power10"})
    {
        EXPECT_TRUE(amd_cpu::isSupportedLabel(label)) << label;
    }
}

TEST(AmdCpuLabel, RejectsEverythingElse)
{
    for (const char* label :
         {"", "temp", "power", "tempx", "temp1a", "in1", "curr1", "fan1",
          "TEMP1", "temp-1", "power 1", "../temp1", "temp1/..", "a/temp1"})
    {
        EXPECT_FALSE(amd_cpu::isSupportedLabel(label)) << label;
    }
}

TEST(AmdCpuTempScale, SelectsByDriverName)
{
    EXPECT_EQ(amd_cpu::tempScaleFactorForDriver("sbtsi_i3c"), 1000U);
    EXPECT_EQ(amd_cpu::tempScaleFactorForDriver("sbrmi_i3c"), 1U);
}

// Guessing a factor for an unknown driver would be off by 1000x.
TEST(AmdCpuTempScale, UnknownDriverHasNoFactor)
{
    EXPECT_FALSE(amd_cpu::tempScaleFactorForDriver(""));
    EXPECT_FALSE(amd_cpu::tempScaleFactorForDriver("lm75"));
}

class AmdCpuHwmonName : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        dir = std::filesystem::temp_directory_path() / "amdcpu_hwmon_test";
        std::filesystem::remove_all(dir);
        std::filesystem::create_directories(dir);
    }
    void TearDown() override
    {
        std::filesystem::remove_all(dir);
    }
    void writeName(const std::string& content) const
    {
        std::ofstream(dir / "name") << content;
    }
    std::filesystem::path dir;
};

TEST_F(AmdCpuHwmonName, ReadsAndTrims)
{
    writeName("sbtsi_i3c\n");
    EXPECT_EQ(amd_cpu::readHwmonName(dir.string()), "sbtsi_i3c");
}

TEST_F(AmdCpuHwmonName, MissingOrEmptyIsUnreadable)
{
    EXPECT_FALSE(amd_cpu::readHwmonName(dir.string()));
    writeName("\n");
    EXPECT_FALSE(amd_cpu::readHwmonName(dir.string()));
}

TEST(AmdCpuNaming, DefaultNameUsesConfigName)
{
    EXPECT_EQ(amd_cpu::makeNamePrefix("SBRMI_DIMM_CPU_P1", 5, "abc"),
              "SBRMI_DIMM_CPU_P1");
    EXPECT_EQ(amd_cpu::makeSensorName("SBRMI_DIMM_CPU_P1", "power1"),
              "SBRMI_DIMM_CPU_P1_power1");
}

TEST(AmdCpuNaming, FallsBackToDeviceIdentity)
{
    EXPECT_EQ(amd_cpu::makeNamePrefix(std::nullopt, 4, "22400001119"),
              "AMDCPU_4_22400001119");
    EXPECT_EQ(amd_cpu::makeNamePrefix(std::string(), 4, "22400001119"),
              "AMDCPU_4_22400001119");
}

// Two CPUs with the same labels must not end up with the same sensor name.
TEST(AmdCpuNaming, TwoCpusGetDistinctNames)
{
    std::string cpu0 = amd_cpu::makeSensorName(
        amd_cpu::makeNamePrefix(std::nullopt, 4, "22400001119"), "power1");
    std::string cpu1 = amd_cpu::makeSensorName(
        amd_cpu::makeNamePrefix(std::nullopt, 5, "22401001119"), "power1");
    EXPECT_NE(cpu0, cpu1);
    EXPECT_NE(cpu0, "power1");
}

TEST(AmdCpuNaming, DuplicateObjectNameIsRejected)
{
    std::map<std::string, std::string> claimed;
    EXPECT_TRUE(amd_cpu::claimName(claimed, "P0_CPU__PWR", "cfg0/power1"));
    EXPECT_FALSE(amd_cpu::claimName(claimed, "P0_CPU__PWR", "cfg1/power1"));
    EXPECT_TRUE(amd_cpu::claimName(claimed, "P1_CPU__PWR", "cfg1/power1"));
}

} // namespace
