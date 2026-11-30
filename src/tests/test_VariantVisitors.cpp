#include "Utils.hpp"
#include "VariantVisitors.hpp"

#include <cstdint>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

namespace
{

TEST(VariantVisitorsTest, NumericVisitor_ArithmeticTypes_Converted)
{
    BasicVariantType d = 2.5;
    BasicVariantType u = uint64_t{7};
    BasicVariantType i = int32_t{-3};
    BasicVariantType b = true;

    EXPECT_DOUBLE_EQ(std::visit(VariantToDoubleVisitor(), d), 2.5);
    EXPECT_FLOAT_EQ(std::visit(VariantToFloatVisitor(), d), 2.5F);
    EXPECT_EQ(std::visit(VariantToIntVisitor(), d), 2);
    EXPECT_EQ(std::visit(VariantToUnsignedIntVisitor(), u), 7U);
    EXPECT_EQ(std::visit(VariantToIntVisitor(), i), -3);
    EXPECT_DOUBLE_EQ(std::visit(VariantToDoubleVisitor(), b), 1.0);
}

TEST(VariantVisitorsTest, NumericVisitor_String_ThrowsInvalidArgument)
{
    BasicVariantType s = std::string("12");
    EXPECT_THROW(std::visit(VariantToDoubleVisitor(), s),
                 std::invalid_argument);
    EXPECT_THROW(std::visit(VariantToIntVisitor(), s), std::invalid_argument);
}

TEST(VariantVisitorsTest, NumericVisitor_Vector_ThrowsInvalidArgument)
{
    BasicVariantType v = std::vector<std::string>{"a"};
    EXPECT_THROW(std::visit(VariantToUnsignedIntVisitor(), v),
                 std::invalid_argument);
    EXPECT_THROW(std::visit(VariantToFloatVisitor(), v), std::invalid_argument);
}

TEST(VariantVisitorsTest, StringVisitor_String_ReturnedAsIs)
{
    BasicVariantType s = std::string("greater than");
    EXPECT_EQ(std::visit(VariantToStringVisitor(), s), "greater than");
}

TEST(VariantVisitorsTest, StringVisitor_Arithmetic_ConvertedWithToString)
{
    BasicVariantType u = uint64_t{42};
    BasicVariantType i = int64_t{-1};
    EXPECT_EQ(std::visit(VariantToStringVisitor(), u), "42");
    EXPECT_EQ(std::visit(VariantToStringVisitor(), i), "-1");
}

TEST(VariantVisitorsTest, StringVisitor_Vector_ThrowsInvalidArgument)
{
    BasicVariantType v = std::vector<uint8_t>{1, 2};
    EXPECT_THROW(std::visit(VariantToStringVisitor(), v),
                 std::invalid_argument);
}

TEST(VariantVisitorsTest, NumArrayVisitor_MatchingVector_Converted)
{
    BasicVariantType v = std::vector<uint64_t>{1, 2, 0xff};
    auto out = std::visit(VariantToNumArrayVisitor<uint8_t, uint64_t>(), v);
    EXPECT_EQ(out, (std::vector<uint8_t>{1, 2, 0xff}));
}

TEST(VariantVisitorsTest, NumArrayVisitor_OverflowingValues_Truncated)
{
    // Documents pre-scan finding #31: values above 0xff are truncated.
    BasicVariantType v = std::vector<uint64_t>{0x1ff, 256};
    auto out = std::visit(VariantToNumArrayVisitor<uint8_t, uint64_t>(), v);
    EXPECT_EQ(out, (std::vector<uint8_t>{0xff, 0}));
}

TEST(VariantVisitorsTest, NumArrayVisitor_EmptyVector_ReturnsEmpty)
{
    BasicVariantType v = std::vector<uint64_t>{};
    auto out = std::visit(VariantToNumArrayVisitor<uint8_t, uint64_t>(), v);
    EXPECT_TRUE(out.empty());
}

TEST(VariantVisitorsTest, NumArrayVisitor_WrongType_ThrowsInvalidArgument)
{
    BasicVariantType s = std::string("1,2");
    BasicVariantType bytes = std::vector<uint8_t>{1};
    EXPECT_THROW(std::visit(VariantToNumArrayVisitor<uint8_t, uint64_t>(), s),
                 std::invalid_argument);
    EXPECT_THROW(std::visit(VariantToNumArrayVisitor<uint8_t, uint64_t>(),
                            bytes),
                 std::invalid_argument);
}

} // namespace

namespace
{

// One value for every BasicVariantType alternative, in declaration order.
std::vector<BasicVariantType> allAlternatives()
{
    return {std::vector<std::string>{"a"},
            std::vector<uint8_t>{1},
            std::vector<uint64_t>{2},
            std::string("s"),
            int64_t{-4},
            uint64_t{5},
            6.5,
            int32_t{-7},
            uint32_t{8},
            int16_t{-9},
            uint16_t{10},
            uint8_t{11},
            true};
}

template <typename Visitor>
size_t countRejected(const Visitor& visitor)
{
    size_t rejected = 0;
    for (const auto& value : allAlternatives())
    {
        try
        {
            std::visit(visitor, value);
        }
        catch (const std::invalid_argument&)
        {
            ++rejected;
        }
    }
    return rejected;
}

TEST(VariantVisitorsTest, NumericVisitors_AllAlternatives_RejectNonArithmetic)
{
    // Three vector alternatives plus std::string are rejected.
    EXPECT_EQ(countRejected(VariantToFloatVisitor()), 4U);
    EXPECT_EQ(countRejected(VariantToIntVisitor()), 4U);
    EXPECT_EQ(countRejected(VariantToUnsignedIntVisitor()), 4U);
    EXPECT_EQ(countRejected(VariantToDoubleVisitor()), 4U);
}

TEST(VariantVisitorsTest, StringVisitor_AllAlternatives_RejectVectors)
{
    EXPECT_EQ(countRejected(VariantToStringVisitor()), 3U);
}

TEST(VariantVisitorsTest, NumArrayVisitor_AllAlternatives_AcceptOnlyU64Vector)
{
    EXPECT_EQ(countRejected(VariantToNumArrayVisitor<uint8_t, uint64_t>()),
              allAlternatives().size() - 1);
}

} // namespace
