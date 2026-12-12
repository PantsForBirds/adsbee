#include "gtest/gtest.h"
#include "lr2021_rssi_levels.hh"

namespace {
// The chip's view: count of packets received and the newest-first levels of the last ones.
struct Chip {
    uint8_t count = 0;
    uint8_t ring[32] = {};
    void Receive(uint8_t level) { ring[count++ & 31] = level; }
    void Levels(uint8_t* out, uint8_t n) const {
        for (uint8_t k = 0; k < n; k++) out[k] = ring[static_cast<uint8_t>(count - 1 - k) & 31];
    }
};
}  // namespace

TEST(LR2021RssiLevels, PairsEachPacketWithItsLevel) {
    Chip chip;
    LR2021RssiLevels m;
    uint8_t next = 40, expect = 40;
    // Reads of 1..6 packets, enough levels, the count wrapping past 255.
    for (int r = 0; r < 200; r++) {
        const uint8_t n = 1 + r % 6;
        for (uint8_t k = 0; k < n; k++) chip.Receive(next++);
        uint8_t levels[18];
        chip.Levels(levels, n + 2);
        m.BeginRead(levels, n + 2, chip.count, n);
        for (uint8_t i = 0; i < n; i++) {
            uint8_t lvl = 0;
            ASSERT_TRUE(m.Level(i, &lvl));
            EXPECT_EQ(lvl, expect++);
        }
        m.EndRead(n);
    }
    EXPECT_EQ(m.realign_count, 0u);
}

TEST(LR2021RssiLevels, CountOneBehindAndShortWindow) {
    Chip chip;
    LR2021RssiLevels m;
    uint8_t levels[18];
    for (uint8_t k = 0; k < 3; k++) chip.Receive(50 + k);
    chip.Levels(levels, 4);
    m.BeginRead(levels, 4, chip.count, 3);  // Anchors.
    m.EndRead(3);
    // 3 packets in the FIFO, but the chip has counted only 2 of them: the last gets no level, the others match.
    chip.Receive(60);
    chip.Receive(61);
    chip.Levels(levels, 4);
    m.BeginRead(levels, 4, chip.count, 3);
    uint8_t lvl = 0;
    ASSERT_TRUE(m.Level(0, &lvl));
    EXPECT_EQ(lvl, 60);
    ASSERT_TRUE(m.Level(1, &lvl));
    EXPECT_EQ(lvl, 61);
    EXPECT_FALSE(m.Level(2, &lvl));
    m.EndRead(3);
    chip.Receive(62);  // Its count catches up.
    for (uint8_t k = 0; k < 4; k++) chip.Receive(70 + k);
    // Window of 2 levels for 4 packets: only the newest two get one.
    chip.Levels(levels, 2);
    m.BeginRead(levels, 2, chip.count, 4);
    EXPECT_FALSE(m.Level(0, &lvl));
    EXPECT_FALSE(m.Level(1, &lvl));
    ASSERT_TRUE(m.Level(2, &lvl));
    EXPECT_EQ(lvl, 72);
    ASSERT_TRUE(m.Level(3, &lvl));
    EXPECT_EQ(lvl, 73);
    m.EndRead(4);
    EXPECT_EQ(m.realign_count, 0u);
}

TEST(LR2021RssiLevels, ReadsWithoutLevelsStillCount) {
    Chip chip;
    LR2021RssiLevels m;
    uint8_t levels[18], lvl = 0;
    chip.Receive(50);
    chip.Levels(levels, 3);
    m.BeginRead(levels, 3, chip.count, 1);
    m.EndRead(1);
    for (uint8_t k = 0; k < 11; k++) chip.Receive(51 + k);  // An IRQ-paced read: no levels.
    m.BeginRead(nullptr, 0, 0, 11);
    EXPECT_FALSE(m.Level(0, &lvl));
    m.EndRead(11);
    chip.Receive(80);
    chip.Levels(levels, 3);
    m.BeginRead(levels, 3, chip.count, 1);
    ASSERT_TRUE(m.Level(0, &lvl));
    EXPECT_EQ(lvl, 80);
    m.EndRead(1);
    EXPECT_EQ(m.realign_count, 0u);
}

TEST(LR2021RssiLevels, RealignsAfterAMissedPacket) {
    Chip chip;
    LR2021RssiLevels m;
    uint8_t levels[18], lvl = 0;
    chip.Receive(50);
    chip.Levels(levels, 3);
    m.BeginRead(levels, 3, chip.count, 1);
    m.EndRead(1);
    chip.Receive(51);  // Counted by the chip, never reached the FIFO.
    chip.Receive(52);
    chip.Levels(levels, 3);
    m.BeginRead(levels, 3, chip.count, 1);
    ASSERT_TRUE(m.Level(0, &lvl));
    EXPECT_EQ(lvl, 52);
    m.EndRead(1);
    EXPECT_EQ(m.realign_count, 1u);
}

TEST(LR2021RssiLevels, Calibration) {
    RawModeSPacket p;
    LR2021RssiLevels::SetSignalLevel(p, 80, false);
    EXPECT_EQ(p.sigs_dbm, -78);
    EXPECT_FALSE(p.flags & RawModeSPacket::kFlagSigsSaturated);
    p = RawModeSPacket();
    LR2021RssiLevels::SetSignalLevel(p, 54, false);  // At the MODE_S ceiling.
    EXPECT_EQ(p.sigs_dbm, LR2021RssiLevels::kCeilingModeSDbm);
    EXPECT_TRUE(p.flags & RawModeSPacket::kFlagSigsSaturated);
    p = RawModeSPacket();
    LR2021RssiLevels::SetSignalLevel(p, 10, true);  // DF17 mode: linear to 0 dBm.
    EXPECT_EQ(p.sigs_dbm, -9);
    EXPECT_FALSE(p.flags & RawModeSPacket::kFlagSigsSaturated);
}

// IRQ-paced chain reads: the count comes after the read, with more packets counted that are still in the FIFO.
TEST(LR2021RssiLevels, CountAfterReadPairsChainReads) {
    Chip chip;
    LR2021RssiLevels m;
    uint8_t levels[18];
    uint8_t next = 30, expect = 30;
    // Anchor with a loop read of 2 packets.
    for (int k = 0; k < 2; k++) chip.Receive(next++);
    chip.Levels(levels, 4);
    m.BeginRead(levels, 4, chip.count, 2);
    m.EndRead(2);
    expect += 2;
    for (int r = 0; r < 100; r++) {
        // 11 packets read by the chain, then 0..7 more arrive before its GetAndClearFifoIrqFlags.
        const uint8_t extra = r % 8;
        for (int k = 0; k < 11 + extra; k++) chip.Receive(next++);
        chip.Levels(levels, 18);
        m.BeginRead(levels, 18, chip.count, 11, true);
        for (uint8_t i = 0; i < 11; i++) {
            uint8_t lvl = 0;
            ASSERT_TRUE(m.Level(i, &lvl)) << "read " << r << " packet " << int(i);
            EXPECT_EQ(lvl, expect++);
        }
        m.EndRead(11);
        // The loop drain reads the rest, level sampled before its read.
        chip.Levels(levels, extra + 2);
        m.BeginRead(levels, extra + 2, chip.count, extra);
        for (uint8_t i = 0; i < extra; i++) {
            uint8_t lvl = 0;
            ASSERT_TRUE(m.Level(i, &lvl));
            EXPECT_EQ(lvl, expect++);
        }
        m.EndRead(extra);
    }
    EXPECT_EQ(m.realign_count, 0u);
}

TEST(LR2021RssiLevels, CountAfterReadNeverAnchors) {
    Chip chip;
    LR2021RssiLevels m;
    uint8_t levels[18];
    for (int k = 0; k < 13; k++) chip.Receive(70 + k);
    chip.Levels(levels, 18);
    // First read after a reset is a chain read: no levels until a loop read lines the counts up.
    m.BeginRead(levels, 18, chip.count, 11, true);
    uint8_t lvl = 0;
    EXPECT_FALSE(m.Level(0, &lvl));
    m.EndRead(11);
    chip.Levels(levels, 4);
    m.BeginRead(levels, 4, chip.count, 2);
    ASSERT_TRUE(m.Level(0, &lvl));
    EXPECT_EQ(lvl, 81);
    ASSERT_TRUE(m.Level(1, &lvl));
    EXPECT_EQ(lvl, 82);
    m.EndRead(2);
    EXPECT_EQ(m.realign_count, 0u);
    // Counts out of step (packets dropped unread): the chain read gets no levels and the next loop read realigns.
    for (int k = 0; k < 40; k++) chip.Receive(1);
    for (int k = 0; k < 11; k++) chip.Receive(90 + k);
    chip.Levels(levels, 18);
    m.BeginRead(levels, 18, chip.count, 11, true);
    EXPECT_FALSE(m.Level(10, &lvl));
    m.EndRead(11);
    EXPECT_EQ(m.realign_count, 1u);
    chip.Receive(120);
    chip.Levels(levels, 3);
    m.BeginRead(levels, 3, chip.count, 1);
    ASSERT_TRUE(m.Level(0, &lvl));
    EXPECT_EQ(lvl, 120);
    m.EndRead(1);
    EXPECT_EQ(m.realign_count, 1u);
}
