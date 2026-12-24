#include "gtest/gtest.h"
#include "settings.hh"
#include "utils/watchdog_timeout.hh"

// The watchdog as the CC13x4 Technical Reference Manual describes it: the MCU clock / 32 counts down from the load value,
// the first timeout reloads it, the second one resets the chip.
static double SecondsToReset(uint32_t load) { return 2.0 * load / (48e6 / 32); }

TEST(WatchdogTimeout, ResetsAtTheSetTime) {
    for (uint32_t sec : {5u, 6u, 10u, 60u, 89u, 90u, 3600u, WatchdogTimeout::kMaxSec}) {
        EXPECT_TRUE(WatchdogTimeout::IsValid(sec));
        EXPECT_DOUBLE_EQ(SecondsToReset(WatchdogTimeout::LoadValue(sec)), sec);
    }
}

TEST(WatchdogTimeout, LongestTimeoutFitsTheCounter) {
    EXPECT_EQ(WatchdogTimeout::kMaxSec, 5726u);  // AT+HELP and the docs name it.
    EXPECT_LE(static_cast<uint64_t>(WatchdogTimeout::kMaxSec) * WatchdogTimeout::kLoadPerSec, UINT32_MAX);
    EXPECT_GT(static_cast<uint64_t>(WatchdogTimeout::kMaxSec + 1) * WatchdogTimeout::kLoadPerSec, UINT32_MAX);
    // The wake timer in SYNC sleep is set in microseconds, for half the timeout.
    EXPECT_LE(static_cast<uint64_t>(WatchdogTimeout::kMaxSec) * 500 * 1000, UINT32_MAX);
}

TEST(WatchdogTimeout, ClampsStoredValues) {
    EXPECT_EQ(WatchdogTimeout::Clamp(0), 0u);  // Off stays off.
    EXPECT_EQ(WatchdogTimeout::Clamp(1), WatchdogTimeout::kMinSec);
    EXPECT_EQ(WatchdogTimeout::Clamp(WatchdogTimeout::kMinSec - 1), WatchdogTimeout::kMinSec);
    EXPECT_EQ(WatchdogTimeout::Clamp(WatchdogTimeout::kMinSec), WatchdogTimeout::kMinSec);
    EXPECT_EQ(WatchdogTimeout::Clamp(10), 10u);
    EXPECT_EQ(WatchdogTimeout::Clamp(WatchdogTimeout::kMaxSec), WatchdogTimeout::kMaxSec);
    EXPECT_EQ(WatchdogTimeout::Clamp(WatchdogTimeout::kMaxSec + 1), WatchdogTimeout::kMaxSec);
    EXPECT_EQ(WatchdogTimeout::Clamp(65535), WatchdogTimeout::kMaxSec);
    EXPECT_EQ(WatchdogTimeout::Clamp(UINT32_MAX), WatchdogTimeout::kMaxSec);
}

TEST(WatchdogTimeout, RangeForAT) {
    EXPECT_TRUE(WatchdogTimeout::IsValid(0));
    EXPECT_FALSE(WatchdogTimeout::IsValid(1));
    EXPECT_FALSE(WatchdogTimeout::IsValid(WatchdogTimeout::kMinSec - 1));
    EXPECT_FALSE(WatchdogTimeout::IsValid(WatchdogTimeout::kMaxSec + 1));
    EXPECT_FALSE(WatchdogTimeout::IsValid(UINT32_MAX));
    EXPECT_TRUE(WatchdogTimeout::IsValid(SettingsManager::Settings::kDefaultWatchdogTimeoutSec));
}
