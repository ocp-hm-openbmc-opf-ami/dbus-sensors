// Copyright (c) 2026 AMI, A Lattice Company
#pragma once

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <fstream>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <type_traits>
#include <variant>

// Pure helpers for validating Entity Manager configuration and hwmon data. They
// do not touch D-Bus or asio so they can be unit tested on their own.
namespace amd_cpu
{

// The two I3C drivers report temperature in different units: sbtsi_i3c in
// millidegrees C (hwmon ABI), sbrmi_i3c (DIMM temperature) in whole degrees C.
static constexpr unsigned int sbrmiTempScaleFactor = 1;
static constexpr unsigned int sbtsiTempScaleFactor = 1000;

// Non-throwing replacement for VariantToUnsignedIntVisitor, which throws on a
// mistyped Entity Manager property. Accepts any non-negative integer type up to
// maxValue and rejects strings, bools, doubles and out-of-range values.
template <typename Variant>
std::optional<uint64_t> getUnsigned(
    const Variant& value,
    uint64_t maxValue = std::numeric_limits<uint64_t>::max())
{
    return std::visit(
        [maxValue](const auto& val) -> std::optional<uint64_t> {
            using T = std::decay_t<decltype(val)>;
            if constexpr (std::is_integral_v<T> && !std::is_same_v<T, bool>)
            {
                if constexpr (std::is_signed_v<T>)
                {
                    if (val < 0)
                    {
                        return std::nullopt;
                    }
                }
                auto converted = static_cast<uint64_t>(val);
                if (converted > maxValue)
                {
                    return std::nullopt;
                }
                return converted;
            }
            else
            {
                return std::nullopt;
            }
        },
        value);
}

// The I3C device name needs the PID as hex ("4-22400001119"). EM turns a
// "0x..." string into an integer, so accept either form. A double is rejected:
// it cannot carry a 64-bit PID without losing low bits. The result is spliced
// into a sysfs path, so only plain hex digits are allowed.
template <typename Variant>
std::optional<std::string> getAddress(const Variant& value)
{
    if (const auto* str = std::get_if<std::string>(&value))
    {
        std::string address = *str;
        if (address.starts_with("0x") || address.starts_with("0X"))
        {
            address.erase(0, 2);
        }
        constexpr size_t maxHexDigits = 16;
        if (address.empty() || address.size() > maxHexDigits ||
            !std::ranges::all_of(address, [](unsigned char c) {
                return std::isxdigit(c) != 0;
            }))
        {
            return std::nullopt;
        }
        std::ranges::transform(address, address.begin(), [](unsigned char c) {
            return static_cast<char>(std::tolower(c));
        });
        return address;
    }
    std::optional<uint64_t> number = getUnsigned(value);
    if (!number)
    {
        return std::nullopt;
    }
    std::ostringstream hex;
    hex << std::hex << *number;
    return hex.str();
}

// Any numeric (non-bool) value as a double, e.g. a "<label>_MaxValue" range
// override; nullopt for strings, bools and arrays.
template <typename Variant>
std::optional<double> getNumber(const Variant& value)
{
    return std::visit(
        [](const auto& val) -> std::optional<double> {
            using T = std::decay_t<decltype(val)>;
            if constexpr (std::is_arithmetic_v<T> && !std::is_same_v<T, bool>)
            {
                return static_cast<double>(val);
            }
            else
            {
                return std::nullopt;
            }
        },
        value);
}

// A label is spliced into "<hwmon>/<label>_input", so only accept the exact
// "temp<N>" / "power<N>" attribute names; anything else (including "../" or
// "/") could point outside the hwmon directory.
inline bool isSupportedLabel(std::string_view label)
{
    auto digits = [](std::string_view str) {
        return !str.empty() && std::ranges::all_of(str, [](unsigned char c) {
            return std::isdigit(c) != 0;
        });
    };
    return (label.starts_with("temp") && digits(label.substr(4))) ||
           (label.starts_with("power") && digits(label.substr(5)));
}

// Maps an hwmon "name" to its temperature scale factor. Unknown drivers get no
// factor: guessing would publish values that are silently off by 1000x.
inline std::optional<unsigned int> tempScaleFactorForDriver(
    std::string_view hwmonName)
{
    if (hwmonName.starts_with("sbtsi"))
    {
        return sbtsiTempScaleFactor;
    }
    if (hwmonName.starts_with("sbrmi"))
    {
        return sbrmiTempScaleFactor;
    }
    return std::nullopt;
}

// Reads the hwmon "name" attribute; nullopt when it is unreadable or empty.
inline std::optional<std::string> readHwmonName(const std::string& hwmonPath)
{
    std::ifstream nameFile(hwmonPath + "/name");
    std::string name;
    if (!nameFile || !std::getline(nameFile, name))
    {
        return std::nullopt;
    }
    while (!name.empty() &&
           std::isspace(static_cast<unsigned char>(name.back())) != 0)
    {
        name.pop_back();
    }
    if (name.empty())
    {
        return std::nullopt;
    }
    return name;
}

// Prefix for labels without an explicit "<label>_Name": the config's own Name,
// or one derived from the device identity, so every CPU gets distinct names.
inline std::string makeNamePrefix(const std::optional<std::string>& configName,
                                  uint64_t bus, const std::string& address)
{
    if (configName && !configName->empty())
    {
        return *configName;
    }
    return "AMDCPU_" + std::to_string(bus) + "_" + address;
}

inline std::string makeSensorName(const std::string& namePrefix,
                                  const std::string& label)
{
    return namePrefix + "_" + label;
}

// Records that `key` publishes D-Bus object `objectName`; false when another
// sensor already claimed that name.
inline bool claimName(std::map<std::string, std::string>& claimed,
                      const std::string& objectName, const std::string& key)
{
    return claimed.emplace(objectName, key).second;
}

} // namespace amd_cpu
