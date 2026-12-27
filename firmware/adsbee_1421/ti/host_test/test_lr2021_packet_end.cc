// LR2021PacketEnd: on simulated air, a request that goes when WaitTicks() says 0 is never being worked on when a packet
// ends (the times are the ones measured on the bench, see lr2021_packet_end.hh).
#include <algorithm>
#include <random>
#include <vector>

#include "gtest/gtest.h"
#include "lr2021_packet_end.hh"

namespace {

using PacketEnd = LR2021PacketEnd;
constexpr uint32_t kUs = PacketEnd::kTicksPerUs;
constexpr uint32_t kPacketBitsUs = 112;       // Sync edge to the packet's end.
constexpr uint32_t kMinSpacingUs = 124;       // Between two sync edges: the receiver takes one packet at a time.
// Post to the end of the LR2021's work: up to 77 us until NSS rises, then 27 us.
constexpr uint32_t kRequestDoneMaxUs = 104;
constexpr uint32_t kLastHarmfulUs = 117;  // Latest NSS rise after a sync edge that still left bytes in the FIFO.

uint32_t Mask(uint64_t ticks) { return static_cast<uint32_t>(ticks) & PacketEnd::kCounterMask; }

}  // namespace

TEST(LR2021PacketEnd, WaitsForThePacketComingIn) {
    PacketEnd end;
    EXPECT_EQ(end.WaitTicks(1000, 0), PacketEnd::kPacketTicks);
    EXPECT_EQ(end.WaitTicks(1000, 60 * kUs), PacketEnd::kPacketTicks - 60 * kUs);
    EXPECT_EQ(end.WaitTicks(1000, PacketEnd::kPacketTicks), 0u);
    EXPECT_EQ(end.WaitTicks(1000, PacketEnd::kCounterMask), 0u);  // No edge yet.
    // Once the wait is over, the LR2021 has restarted its receiver before the request reaches it (42 us or more later).
    EXPECT_GT(PacketEnd::kPacketTicks + 42 * kUs, kLastHarmfulUs * kUs);
}

TEST(LR2021PacketEnd, WaitsForAPacketThatMayHaveStartedUnseen) {
    PacketEnd end;
    end.OnLineCleared(5000, 60 * kUs);  // The packet of the latched edge still comes in: no other one can.
    EXPECT_EQ(end.WaitTicks(5000, PacketEnd::kPacketTicks), 0u);
    const uint32_t now = PacketEnd::kCounterMask - 100;  // The timer wraps meanwhile.
    end.OnLineCleared(now, 300 * kUs);
    EXPECT_EQ(end.WaitTicks(now, 300 * kUs), PacketEnd::kPacketTicks);
    EXPECT_EQ(end.WaitTicks(Mask(uint64_t{now} + 50 * kUs), 350 * kUs), PacketEnd::kPacketTicks - 50 * kUs);
    EXPECT_EQ(end.WaitTicks(Mask(uint64_t{now} + 114 * kUs), 414 * kUs), 0u);
    EXPECT_EQ(end.WaitTicks(Mask(uint64_t{now} + 50 * kUs), 350 * kUs), 0u);  // Forgotten, also after a timer wrap.
    end.OnLineCleared(now, 300 * kUs);
    end.Reset();
    EXPECT_EQ(end.WaitTicks(now, 300 * kUs), 0u);
}

// Random air from sparse to back to back. The bus is busy at times: the sync line then stays latched from its first
// edge, and later packets start unseen, as on the board.
TEST(LR2021PacketEnd, NoRequestRunsAcrossAPacketsEnd) {
    std::mt19937 rng(3603);
    for (const uint32_t mean_gap_us : {5000u, 500u, 100u, 20u, 0u}) {
        std::vector<uint64_t> edges;
        uint64_t t = 1000 * kUs;
        std::exponential_distribution<double> gap(mean_gap_us > 0 ? 1.0 / mean_gap_us : 1e9);
        while (edges.size() < 20000) {
            edges.push_back(t);
            t += static_cast<uint64_t>((kMinSpacingUs + gap(rng)) * kUs);
        }
        PacketEnd end;
        uint64_t now = edges[0], newest_seen = 0;
        size_t next = 0;
        bool latched = false;
        uint32_t requests = 0, waited = 0;
        const auto see_edges = [&](uint64_t until, bool bus_free) {
            for (; next < edges.size() && edges[next] <= until; next++) {
                if (!latched) {
                    newest_seen = edges[next];
                    latched = !bus_free;  // A free bus clears the latch at once.
                }
            }
        };
        while (next < edges.size() - 10) {
            const uint64_t bus_busy_until = now + std::uniform_int_distribution<uint32_t>(0, 400)(rng) * kUs;
            see_edges(bus_busy_until, false);
            now = bus_busy_until;
            if (latched) {
                end.OnLineCleared(Mask(now), Mask(now - newest_seen));
                latched = false;
            }
            uint32_t holds = 0;
            while (const uint32_t left = end.WaitTicks(Mask(now), Mask(now - newest_seen))) {
                now += left;
                see_edges(now, true);
                waited++;
                ASSERT_LE(++holds, 3u);  // LR2021::kMaxPacketEndHolds is only a backstop.
            }
            requests++;
            const auto it = std::lower_bound(edges.begin(), edges.end(), now - 200 * kUs);
            for (auto e = it; e != edges.end() && *e < now + 200 * kUs; ++e) {
                const uint64_t packet_end = *e + kPacketBitsUs * kUs;
                EXPECT_FALSE(packet_end > now && packet_end < now + kRequestDoneMaxUs * kUs)
                    << "edge " << (static_cast<int64_t>(*e) - static_cast<int64_t>(now)) / int64_t{kUs} << " us, gap "
                    << mean_gap_us;
            }
        }
        EXPECT_GT(requests, 1000u);
        EXPECT_GT(waited, 50u);
    }
}
