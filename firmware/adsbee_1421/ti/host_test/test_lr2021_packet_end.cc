// LR2021PacketEnd: on simulated air, no frame that ends when HoldTicks() says 0 keeps the LR2021 busy at a packet's end
// (the times are the ones measured on the bench, see lr2021_packet_end.hh).
#include <random>

#include "gtest/gtest.h"
#include "lr2021_packet_end.hh"

namespace {

using PacketEnd = LR2021PacketEnd;
constexpr uint32_t kUs = PacketEnd::kTicksPerUs;
constexpr uint32_t kPacketEndUs = 112;     // After its sync edge.
constexpr uint32_t kLastHarmfulUs = 117;   // Latest NSS edge that still cut the next reply off.
constexpr uint32_t kSlowestFrameUs = 27;   // The LR2021's work after NSS rises.

}  // namespace

TEST(LR2021PacketEnd, FramesDoNotEndWithAPacket) {
    for (uint32_t age = 0; age < 400 * kUs; age += 7) {
        const uint32_t end = age + PacketEnd::HoldTicks(age);  // When NSS rises, from the packet's sync edge.
        EXPECT_TRUE(end + kSlowestFrameUs * kUs < kPacketEndUs * kUs || end > kLastHarmfulUs * kUs) << age;
        EXPECT_LE(end - age, 38 * kUs);
    }
    EXPECT_EQ(PacketEnd::HoldTicks(0), 0u);
    EXPECT_EQ(PacketEnd::HoldTicks(100 * kUs), 18 * kUs);
    EXPECT_EQ(PacketEnd::HoldTicks(PacketEnd::kCounterMask), 0u);  // No edge yet.
    // A frame that ends right after the wait is done before the next packet, which starts after 122 us or more, ends.
    EXPECT_LT(PacketEnd::kQuietToTicks + kSlowestFrameUs * kUs, PacketEnd::kNextEdgeTicks + kPacketEndUs * kUs);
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
}
