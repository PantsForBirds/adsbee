#include <gtest/gtest.h>

#include "../../esp/main/peripherals/bmp280/bmp581_utils.hh"

TEST(BMP581Utils, DecodesPressureAndPositiveTemperature) {
    const uint8_t sample[] = {0x00, 0x00, 0x19, 0x00, 0xA8, 0x61};
    float pressure_hpa = 0.0f;
    float temperature_deg_c = 0.0f;

    ASSERT_TRUE(BMP581::DecodeSample(sample, pressure_hpa, temperature_deg_c));
    EXPECT_FLOAT_EQ(pressure_hpa, 1000.0f);
    EXPECT_FLOAT_EQ(temperature_deg_c, 25.0f);
}

TEST(BMP581Utils, DecodesSignedNegativeTemperature) {
    const uint8_t sample[] = {0x00, 0x00, 0xF6, 0x00, 0xA8, 0x61};
    float pressure_hpa = 0.0f;
    float temperature_deg_c = 0.0f;

    ASSERT_TRUE(BMP581::DecodeSample(sample, pressure_hpa, temperature_deg_c));
    EXPECT_FLOAT_EQ(pressure_hpa, 1000.0f);
    EXPECT_FLOAT_EQ(temperature_deg_c, -10.0f);
}

TEST(BMP581Utils, RejectsInvalidRawPressure) {
    const uint8_t sample[] = {0x00, 0x00, 0x19, 0x00, 0x00, 0x00};
    float pressure_hpa = 123.0f;
    float temperature_deg_c = 456.0f;

    EXPECT_FALSE(BMP581::DecodeSample(sample, pressure_hpa, temperature_deg_c));
    EXPECT_FLOAT_EQ(pressure_hpa, 123.0f);
    EXPECT_FLOAT_EQ(temperature_deg_c, 456.0f);
}

TEST(BMP581Utils, DecodesFractionalValuesInRegisterOrder) {
    const uint8_t sample[] = {0x00, 0x80, 0x15, 0x40, 0xF3, 0x62};
    float pressure_hpa = 0.0f;
    float temperature_deg_c = 0.0f;

    ASSERT_TRUE(BMP581::DecodeSample(sample, pressure_hpa, temperature_deg_c));
    EXPECT_FLOAT_EQ(pressure_hpa, 1013.25f);
    EXPECT_FLOAT_EQ(temperature_deg_c, 21.5f);
}
