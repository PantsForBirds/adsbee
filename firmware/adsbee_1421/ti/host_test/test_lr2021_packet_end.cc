// LR2021PacketEnd: no request that ends when HoldTicks() says 0 keeps the LR2021 busy at a packet's end (the times are
// the ones measured on the bench, see lr2021_packet_end.hh).
#include "gtest/gtest.h"
#include "lr2021_packet_end.hh"

namespace {

using PacketEnd = LR2021PacketEnd;
constexpr uint32_t kUs = PacketEnd::kTicksPerUs;
constexpr uint32_t kPacketEndUs = 112;     // After its sync edge.
constexpr uint32_t kLastHarmfulUs = 117;   // Latest NSS edge that still cut the next reply off.
constexpr uint32_t kSlowestRequestUs = 27;   // The LR2021's work after NSS rises.
constexpr uint32_t kLongestWayUs = 14;       // From the look at the newest edge until NSS rises.

}  // namespace

TEST(LR2021PacketEnd, RequestsDoNotEndWithAPacket) {
    for (uint32_t age = 0; age < 400 * kUs; age += 7) {
        const uint32_t end = age + PacketEnd::HoldTicks(age);  // When NSS may rise, from the packet's sync edge.
        EXPECT_TRUE(end + (kLongestWayUs + kSlowestRequestUs) * kUs < kPacketEndUs * kUs || end > kLastHarmfulUs * kUs)
            << age;
        EXPECT_LE(end - age, 48 * kUs);
    }
    EXPECT_EQ(PacketEnd::HoldTicks(0), 0u);
    EXPECT_EQ(PacketEnd::HoldTicks(100 * kUs), 18 * kUs);
    EXPECT_EQ(PacketEnd::HoldTicks(PacketEnd::kCounterMask), 0u);  // No edge yet.
    // A request that ends right after the wait is done before the next packet, which starts after 122 us or more, ends.
    EXPECT_LT(PacketEnd::kQuietToTicks + kSlowestRequestUs * kUs, PacketEnd::kNextEdgeTicks + kPacketEndUs * kUs);
}

TEST(LR2021PacketEnd, UnseenPacket) {
    PacketEnd end;
    uint32_t now = 5000 * kUs;
    EXPECT_EQ(end.UnseenTicks(now, 500 * kUs), 0u);
    end.OnLineCleared(now, 119 * kUs);  // Nothing can have started since that packet.
    EXPECT_EQ(end.UnseenTicks(now, 119 * kUs), 0u);
    end.OnLineCleared(now, 300 * kUs);
    EXPECT_EQ(end.UnseenTicks(now, 300 * kUs), PacketEnd::kQuietToTicks);
    EXPECT_EQ(end.UnseenTicks(now + 50 * kUs, 350 * kUs), PacketEnd::kQuietToTicks - 50 * kUs);
    EXPECT_EQ(end.UnseenTicks(now + 60 * kUs, 3 * kUs), 0u);  // A newer packet comes in, so the unseen one is over.
    EXPECT_EQ(end.UnseenTicks(now + 61 * kUs, 4 * kUs), 0u);
    now = PacketEnd::kCounterMask - 100;  // The timer wraps meanwhile.
    end.OnLineCleared(now, 300 * kUs);
    EXPECT_EQ(end.UnseenTicks((now + 50 * kUs) & PacketEnd::kCounterMask, 350 * kUs),
              PacketEnd::kQuietToTicks - 50 * kUs);
    EXPECT_EQ(end.UnseenTicks((now + 118 * kUs) & PacketEnd::kCounterMask, 418 * kUs), 0u);
    EXPECT_EQ(end.UnseenTicks((now + 50 * kUs) & PacketEnd::kCounterMask, 350 * kUs), 0u);  // Forgotten.

    // A clear that has only started: the line hides packets until it is done.
    const uint32_t clear_us = PacketEnd::kClearTicks / kUs;
    now = 5000 * kUs;
    end.OnClearStarted(now, (121 - clear_us) * kUs);  // Done before the next packet can start.
    EXPECT_EQ(end.UnseenTicks(now, (121 - clear_us) * kUs), 0u);
    end.OnClearStarted(now, (122 - clear_us) * kUs);
    EXPECT_EQ(end.UnseenTicks(now, (122 - clear_us) * kUs), PacketEnd::kMaxUnseenTicks);
    EXPECT_EQ(end.UnseenTicks(now + PacketEnd::kQuietToTicks, 500 * kUs), PacketEnd::kClearTicks);
    EXPECT_EQ(end.UnseenTicks(now + PacketEnd::kMaxUnseenTicks, 500 * kUs), 0u);
}
