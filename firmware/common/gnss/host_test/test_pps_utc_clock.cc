#include "gtest/gtest.h"
#include "gnss/pps_utc_clock.hh"

TEST(PPSUTCClock, AnchorsToLabeledEdge) {
    PPSUTCClock clock;
    clock.Label(1000000, 1085000, 1700000005000);
    uint64_t utc_ms = 0;
    ASSERT_TRUE(clock.GetUTCUnixMs(1250000, utc_ms));
    EXPECT_EQ(utc_ms, 1700000005250u);
}

TEST(PPSUTCClock, RejectsLateLabel) {
    PPSUTCClock clock;
    clock.Label(1000000, 1000000 + PPSUTCClock::kMaxLabelDelayUs, 1700000005000);
    uint64_t utc_ms = 42;
    EXPECT_FALSE(clock.GetUTCUnixMs(1600000, utc_ms));
    EXPECT_EQ(utc_ms, 42u);
}

TEST(PPSUTCClock, RejectsFractionalSecond) {
    PPSUTCClock clock;
    clock.Label(1000000, 1085000, 1700000005200);
    uint64_t utc_ms;
    EXPECT_FALSE(clock.GetUTCUnixMs(1100000, utc_ms));
}

TEST(PPSUTCClock, ExpiresAfterHoldover) {
    PPSUTCClock clock;
    clock.Label(1000000, 1085000, 1700000005000);
    uint64_t utc_ms;
    EXPECT_TRUE(clock.GetUTCUnixMs(1000000 + PPSUTCClock::kHoldoverUs - 1, utc_ms));
    EXPECT_FALSE(clock.GetUTCUnixMs(1000000 + PPSUTCClock::kHoldoverUs, utc_ms));
}

TEST(PPSUTCClock, InvalidateDropsAnchor) {
    PPSUTCClock clock;
    clock.Label(1000000, 1085000, 1700000005000);
    clock.Invalidate();
    uint64_t utc_ms;
    EXPECT_FALSE(clock.GetUTCUnixMs(1100000, utc_ms));
}

TEST(PPSUTCClock, HandlesTimerWrap) {
    PPSUTCClock clock;
    clock.Label(0xFFFF0000u, 0xFFFF0000u + 85000, 1700000005000);
    uint64_t utc_ms = 0;
    ASSERT_TRUE(clock.GetUTCUnixMs(0xFFFF0000u + 250000, utc_ms));
    EXPECT_EQ(utc_ms, 1700000005250u);
}
