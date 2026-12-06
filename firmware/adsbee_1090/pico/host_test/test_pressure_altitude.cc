#include "gtest/gtest.h"
#include "pressure_altitude.hh"

#include <limits>

TEST(PressureAltitude, StandardPressureIsZeroAltitude) {
    int32_t altitude_ft = 123;
    ASSERT_TRUE(PressureAltitude::CalculateFeet(1013.25f, 1013.25f, altitude_ft));
    EXPECT_EQ(altitude_ft, 0);
}

TEST(PressureAltitude, ConvertsAboveAndBelowReferencePressure) {
    int32_t altitude_ft = 0;
    ASSERT_TRUE(PressureAltitude::CalculateFeet(900.0f, 1013.25f, altitude_ft));
    EXPECT_GT(altitude_ft, 0);
    ASSERT_TRUE(PressureAltitude::CalculateFeet(1050.0f, 1013.25f, altitude_ft));
    EXPECT_LT(altitude_ft, 0);
}

TEST(PressureAltitude, RejectsInvalidPressureAndReferenceValues) {
    int32_t altitude_ft = 456;
    EXPECT_FALSE(PressureAltitude::CalculateFeet(0.0f, 1013.25f, altitude_ft));
    EXPECT_FALSE(PressureAltitude::CalculateFeet(1013.25f, 1200.0f, altitude_ft));
    EXPECT_FALSE(PressureAltitude::CalculateFeet(std::numeric_limits<float>::quiet_NaN(), 1013.25f, altitude_ft));
    EXPECT_EQ(altitude_ft, 456);
}
