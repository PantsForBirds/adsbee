// LR2021 Mode S detector patterns and settings (lr2021_ook_adsb.hh), checked against a chip-level model of a Mode S
// packet.
#include <random>
#include <vector>

#include "crc.hh"
#include "gtest/gtest.h"
#include "lr2021_ook_adsb.hh"

using namespace LR2021OokAdsb;

// Chips of a Mode S transmission: 16 preamble chips (pulses at 0, 1, 3.5 and 4.5 us), then 2 chips per
// message bit (1 -> 10, 0 -> 01), MSB of msg[0] first.
static std::vector<uint8_t> ModeSChips(const std::vector<uint8_t>& msg) {
    std::vector<uint8_t> chips(kPreambleNumChips, 0);
    chips[0] = chips[2] = chips[7] = chips[9] = 1;
    for (uint8_t byte : msg) {
        for (int b = 7; b >= 0; b--) {
            bool bit = (byte >> b) & 1;
            chips.push_back(bit ? 1 : 0);
            chips.push_back(bit ? 0 : 1);
        }
    }
    return chips;
}

// Chips first..first+len-1 of the stream packed LSB-first, the SetOokDetector pattern layout.
static uint16_t Window(const std::vector<uint8_t>& chips, size_t first, size_t len) {
    uint16_t w = 0;
    for (size_t i = 0; i < len; i++) {
        w |= static_cast<uint16_t>(chips[first + i] & 1) << i;
    }
    return w;
}

static int ChipErrors(uint16_t a, uint16_t b, size_t len) {
    uint16_t x = (a ^ b) & static_cast<uint16_t>((1u << len) - 1u);
    return __builtin_popcount(x);
}

TEST(LR2021OokAdsb, PatternsMatchThePreamble) {
    const std::vector<uint8_t> chips = ModeSChips({0x8D, 0x48, 0x40, 0xD6, 0x20, 0x2C, 0xC3, 0x71, 0xC3, 0x2C, 0xE0,
                                                   0x57, 0x60, 0x98});
    EXPECT_EQ(Window(chips, 0, kPreambleNumChips), kPreambleChips);
    EXPECT_EQ(Window(chips, kModeSPatternFirstChip, kModeSPatternLenChips), kModeSPattern);
    // The pattern ends on the last preamble chip, so the capture starts at message bit 0.
    EXPECT_EQ(kModeSPatternFirstChip + kModeSPatternLenChips, kPreambleNumChips);
    // SetOokDetector maximum.
    EXPECT_LE(kModeSPatternLenChips, 16);
}

TEST(LR2021OokAdsb, PatternValidity) {
    // SetOokDetector: the first two chips of a pattern must be 01 or 10.
    EXPECT_TRUE(PreambleChipsPatternIsValid(0, 15));
    EXPECT_TRUE(PreambleChipsPatternIsValid(6, 15));
    EXPECT_TRUE(PreambleChipsPatternIsValid(7, 15));
    EXPECT_FALSE(PreambleChipsPatternIsValid(3, 15));  // Starts with 00.
    EXPECT_FALSE(PreambleChipsPatternIsValid(10, 15));
    EXPECT_FALSE(PreambleChipsPatternIsValid(15, 15));
    EXPECT_FALSE(PreambleChipsPatternIsValid(0, 16));
    EXPECT_EQ(PreambleChipsPattern(7, 15), 0b000000101);
    EXPECT_EQ(PreambleChipsPattern(0, 9), 0b1010000101);
}

TEST(LR2021OokAdsb, GainStep) {
    EXPECT_EQ(GainStep(0), 13);  // Fixed max gain unless a manual gain is set.
    EXPECT_EQ(GainStep(9), 9);
    EXPECT_EQ(kFrontEndModeNoSaturationBlanking & ~kFrontEndModeMask, 0u);  // Only bits 7:0 are written.
}

// DF17 mode: detector, sync word and header against the chips of every downlink format.
TEST(LR2021OokAdsb, DF17SyncWord) {
    for (uint8_t df = 0; df < 32; df++) {
        const std::vector<uint8_t> chips = ModeSChips({static_cast<uint8_t>(df << 3 | 5), 0xBE, 0xE0});
        EXPECT_EQ(Window(chips, 0, kDF17DetectorLenChips), PreambleChipsPattern(0, kDF17DetectorLenChips - 1));
        uint32_t next = 0;
        for (int i = 0; i < kDF17SyncWordLenChips; i++) next = next << 1 | chips[kDF17DetectorLenChips + i];
        EXPECT_EQ(next == DF17SyncWord(), df >= 16 && df <= 19) << "DF " << int(df);
    }
    EXPECT_TRUE(PreambleChipsPatternIsValid(0, kDF17DetectorLenChips - 1));
}

// The sync word matches nowhere in a frame's data, at any chip phase: a reply of another format is always dropped.
TEST(LR2021OokAdsb, DF17SyncWordIsNotInData) {
    std::mt19937 rng(17);
    for (int n = 0; n < 2000; n++) {
        std::vector<uint8_t> msg(14);
        for (auto& b : msg) b = static_cast<uint8_t>(rng());
        const std::vector<uint8_t> c = ModeSChips(msg);
        for (size_t first = kPreambleNumChips; first + kDF17SyncWordLenChips <= c.size(); first++) {
            uint32_t w = 0;
            for (int i = 0; i < kDF17SyncWordLenChips; i++) w = w << 1 | c[first + i];
            ASSERT_NE(w, DF17SyncWord()) << "random frame " << n << ", chip " << first;
        }
    }
}

// No window of random frames' data, at any chip phase, is within one chip of the detector's pattern.
TEST(LR2021OokAdsb, PatternIsNotInData) {
    std::mt19937 rng(8);
    for (int n = 0; n < 200; n++) {
        std::vector<uint8_t> msg(14);
        for (auto& b : msg) b = static_cast<uint8_t>(rng());
        const std::vector<uint8_t> c = ModeSChips(msg);
        for (size_t first = kPreambleNumChips; first + kModeSPatternLenChips <= c.size(); first++) {
            EXPECT_GE(ChipErrors(Window(c, first, kModeSPatternLenChips), kModeSPattern, kModeSPatternLenChips), 2)
                << "random frame " << n << ", window at chip " << first;
        }
    }
}

static bool FrameBit(const std::vector<uint8_t>& f, size_t i) { return (f[i / 8] >> (7 - i % 8)) & 1u; }

// Captures of valid DF17 and DF18 frames, in place and one bit early, with every CA/CF value, come back as the frame.
TEST(LR2021OokAdsb, DF17Reconstruction) {
    std::mt19937 rng(1421);
    for (int n = 0; n < 100000; n++) {
        const uint8_t df = 17 + (n & 1), ca = (n >> 1) & 7;
        const bool early = (n >> 4) & 1;
        std::vector<uint8_t> frame(14);
        for (auto& b : frame) b = static_cast<uint8_t>(rng());
        frame[0] = static_cast<uint8_t>(df << 3 | ca);
        const uint32_t crc = crc24(frame.data(), 11);
        frame[11] = static_cast<uint8_t>(crc >> 16);
        frame[12] = static_cast<uint8_t>(crc >> 8);
        frame[13] = static_cast<uint8_t>(crc);
        const size_t first = early ? kDF17EarlyHeaderLenBits : kDF17HeaderLenBits;
        uint8_t cap[14] = {};
        for (size_t j = 0; j < 112; j++) {
            const bool bit = first + j < 112 ? FrameBit(frame, first + j) : rng() & 1u;
            cap[j / 8] |= static_cast<uint8_t>(bit << (7 - j % 8));
        }
        uint32_t words[4];
        ASSERT_EQ(ReconstructDF17Frame(cap, sizeof(cap), words, 4), early) << "DF " << int(df) << " CA " << int(ca);
        for (size_t i = 0; i < 112; i++) ASSERT_EQ(((words[i / 32] >> (31 - i % 32)) & 1u) != 0, FrameBit(frame, i));
    }
}

// A DF17 with any one or two wrong bits, and either bit after the frame, is never read as an early DF18. The CRC is
// linear, so one frame per first capability (CA) bit stands for all.
TEST(LR2021OokAdsb, DF17WithWrongBitsStaysDF17) {
    std::mt19937 rng(17);
    for (uint8_t ca : {0, 4, 5, 6, 7}) {
        std::vector<uint8_t> frame(14);
        for (auto& b : frame) b = static_cast<uint8_t>(rng());
        frame[0] = static_cast<uint8_t>(17 << 3 | ca);
        const uint32_t crc = crc24(frame.data(), 11);
        for (int i = 0; i < 3; i++) frame[11 + i] = static_cast<uint8_t>(crc >> (16 - 8 * i));
        for (uint16_t i = kDFNumBits; i < 112; i++) {
            for (uint16_t j = i; j < 112; j++) {
                std::vector<uint8_t> sent = frame;
                flip_bit(sent.data(), i);
                if (j != i) flip_bit(sent.data(), j);
                for (uint8_t after = 0; after < 1 << kDF17HeaderLenBits; after++) {
                    uint8_t cap[14];
                    for (size_t k = 0; k < 14; k++) {
                        const uint8_t next =
                            k < 13 ? sent[k + 1] : static_cast<uint8_t>(after << (8 - kDF17HeaderLenBits));
                        cap[k] = static_cast<uint8_t>(sent[k] << kDF17HeaderLenBits | next >> (8 - kDF17HeaderLenBits));
                    }
                    uint32_t words[4];
                    ASSERT_FALSE(ReconstructDF17Frame(cap, sizeof(cap), words, 4))
                        << "CA " << int(ca) << " bits " << i << ", " << j << " after " << int(after);
                }
            }
        }
    }
}

// Any other capture gets the header bits in front, or one less when it is read as an early one.
TEST(LR2021OokAdsb, DF17ReconstructionOfNoise) {
    std::mt19937 rng(3);
    int num_early_010 = 0;
    for (int n = 0; n < 20000; n++) {
        std::vector<uint8_t> cap(14);
        for (auto& b : cap) b = static_cast<uint8_t>(rng());
        uint32_t words[4];
        const bool early = ReconstructDF17Frame(cap.data(), 14, words, 4);
        const uint8_t start = cap[0] >> 5;
        if (start == 0b010) {
            num_early_010 += early;  // Either one: neither can be corrected.
        } else {
            EXPECT_EQ(early, start == 0b001);
        }
        const size_t first = early ? kDF17EarlyHeaderLenBits : kDF17HeaderLenBits;
        EXPECT_EQ(words[0] >> (32 - first), early ? kDF17EarlyHeaderBits : kDF17HeaderBits);
        for (size_t i = first; i < 128; i++) {
            ASSERT_EQ(((words[i / 32] >> (31 - i % 32)) & 1u) != 0, i - first < 112 && FrameBit(cap, i - first));
        }
    }
    EXPECT_GT(num_early_010, 2000);
}

// The sync event comes where the sync word ends. Both modes stamp message bit 0, at 48 MHz.
TEST(LR2021OokAdsb, StampsMessageBit0) {
    const uint64_t bit_0 = 123456789012;
    EXPECT_EQ(MessageStartTicks(bit_0, false), bit_0);
    const int chips_after_bit_0 = kDF17DetectorLenChips + kDF17SyncWordLenChips - kPreambleNumChips;
    EXPECT_EQ(chips_after_bit_0, 6);
    EXPECT_EQ(MessageStartTicks(bit_0 + chips_after_bit_0 * 24, true), bit_0);  // 0.5 us a chip.
}
