#include "MctpAsioEndpoint.hpp"

#include <cstdint>

#include <gtest/gtest.h>

TEST(MctpAsioEndpointTest, EidAndType_RoundTrip)
{
    MctpAsioEndpoint endpoint(0x12, 0x7E);
    ASSERT_TRUE(endpoint.eid().has_value());
    ASSERT_TRUE(endpoint.type().has_value());
    EXPECT_EQ(*endpoint.eid(), 0x12);
    EXPECT_EQ(*endpoint.type(), 0x7E);
}

TEST(MctpAsioEndpointTest, TypeOnlyConstructor_BindsToAnyEid)
{
    MctpAsioEndpoint endpoint(0x7E);
    ASSERT_TRUE(endpoint.eid().has_value());
    EXPECT_EQ(*endpoint.eid(), 0xFF); // MCTP_ADDR_ANY
    EXPECT_EQ(*endpoint.type(), 0x7E);
}

TEST(MctpAsioEndpointTest, DefaultEndpoint_TooSmallToDecode)
{
    MctpAsioEndpoint endpoint;
    EXPECT_FALSE(endpoint.eid().has_value());
    EXPECT_FALSE(endpoint.type().has_value());
}
