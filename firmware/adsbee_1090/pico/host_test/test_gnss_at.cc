#include <cstdio>
#include <string>

#include "gnss/gnss_at.hh"
#include "gtest/gtest.h"

TEST(GNSSAT, FixFieldsKeepThe1090Format) {
    NMEAParser::GNSSFix fix;
    fix.latitude_awb = FloatDegToAWB(47.6205f);
    fix.longitude_awb = FloatDegToAWB(-122.3493f);
    fix.altitude_ft = 520;
    fix.heading_deg = 271.25f;
    fix.speed_kts = 12;
    fix.num_satellites = 9;
    fix.utc_time_valid = true;
    fix.utc_hour = 7;
    fix.utc_minute = 5;
    fix.utc_second = 3;
    char fields[kGNSSFixFieldsMaxLen];
    FormatGNSSFixFields(fields, sizeof(fields), true, fix, 42);

    // The format AT+GNSS_FIX? and the fix notification used before the helper.
    char lat_str[kAWBDegStrMaxLen], lon_str[kAWBDegStrMaxLen], expected[128];
    FormatAWBDeg(lat_str, sizeof(lat_str), fix.latitude_awb, 6);
    FormatAWBDeg(lon_str, sizeof(lon_str), fix.longitude_awb, 6);
    snprintf(expected, sizeof(expected), "%d,%s,%s,%ld,%.1f,%ld,%u,%s,%lu", 1, lat_str, lon_str, 520L, 271.25, 12L,
             9u, "07:05:03", 42ul);
    EXPECT_STREQ(fields, expected);

    fix.utc_time_valid = false;
    FormatGNSSFixFields(fields, sizeof(fields), false, fix, 0);
    EXPECT_NE(std::string(fields).find(",--:--:--,0"), std::string::npos);
}

TEST(GNSSAT, ParseArgs) {
    using O = GNSSSettingsOptions;
    bool enabled = false, notify = true;
    O::GNSSReceiverType type = O::kGNSSReceiverNone;
    const std::string_view a1[] = {"1", "UBX_MIA", "1"};
    EXPECT_EQ(ParseATGNSSArgs(a1, 3, O::kGNSSReceiverNone, enabled, type, notify), nullptr);
    EXPECT_TRUE(enabled);
    EXPECT_EQ(type, O::kGNSSReceiverUBXMIA);
    EXPECT_TRUE(notify);

    const std::string_view a2[] = {"1"};
    EXPECT_STREQ(ParseATGNSSArgs(a2, 1, O::kGNSSReceiverNone, enabled, type, notify),
                 "Cannot enable GNSS while the saved type is NONE; specify GENERIC or UBX_MIA.");
    EXPECT_EQ(ParseATGNSSArgs(a2, 1, O::kGNSSReceiverGeneric, enabled, type, notify), nullptr);
    EXPECT_EQ(type, O::kGNSSReceiverGeneric);
    EXPECT_FALSE(notify);

    const std::string_view a3[] = {"0", "BOGUS"};
    EXPECT_STREQ(ParseATGNSSArgs(a3, 2, O::kGNSSReceiverNone, enabled, type, notify),
                 "GNSS type must be NONE, GENERIC, or UBX_MIA.");
    const std::string_view a4[] = {"2"};
    EXPECT_STREQ(ParseATGNSSArgs(a4, 1, O::kGNSSReceiverNone, enabled, type, notify), "GNSS enable must be 0 or 1.");
    const std::string_view a5[] = {"0", "", "x"};
    EXPECT_STREQ(ParseATGNSSArgs(a5, 3, O::kGNSSReceiverNone, enabled, type, notify), "GNSS notify must be 0 or 1.");
    EXPECT_STREQ(ParseATGNSSArgs(a5, 0, O::kGNSSReceiverNone, enabled, type, notify),
                 "Requires AT+GNSS=<0|1>[,<NONE|GENERIC|UBX_MIA>[,<0|1>]].");
}
