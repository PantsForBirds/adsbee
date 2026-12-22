// Finding shifted packets in a FIFO read (lr2021_fifo_align.hh).
#include <random>
#include <vector>

#include "crc.hh"
#include "gtest/gtest.h"
#include "lr2021_fifo_align.hh"

using LR2021FifoAlign::FindFrameOffset;
using LR2021FifoAlign::kNoFrame;
using LR2021FifoAlign::kPacketLenBytes;

using Bytes = std::vector<uint8_t>;

static std::mt19937 rng(1421);

static Bytes RandomBytes(size_t n) {
    Bytes b(n);
    for (uint8_t& x : b) x = static_cast<uint8_t>(rng());
    return b;
}

// A valid 112-bit frame of downlink format df with random contents.
static Bytes Frame(uint8_t df) {
    Bytes f = RandomBytes(kPacketLenBytes);
    f[0] = static_cast<uint8_t>(df << 3 | (f[0] & 7));
    const uint32_t crc = crc24(f.data(), kPacketLenBytes - 3);
    f[11] = static_cast<uint8_t>(crc >> 16);
    f[12] = static_cast<uint8_t>(crc >> 8);
    f[13] = static_cast<uint8_t>(crc);
    return f;
}

// What the FIFO holds for a frame: all of it, or without the first four bits and four random bits after it (DF17 mode).
static Bytes Capture(const Bytes& frame, bool df17_mode) {
    if (!df17_mode) return frame;
    Bytes c(kPacketLenBytes);
    for (int i = 0; i < kPacketLenBytes; i++) {
        const uint8_t next = i + 1 < kPacketLenBytes ? frame[i + 1] >> 4 : static_cast<uint8_t>(rng() & 0xF);
        c[i] = static_cast<uint8_t>(frame[i] << 4 | next);
    }
    return c;
}

static void Append(Bytes* a, const Bytes& b) { a->insert(a->end(), b.begin(), b.end()); }

TEST(LR2021FifoAlign, FindsAFrameAtEveryOffset) {
    for (bool df17_mode : {false, true}) {
        for (int offset = 0; offset < kPacketLenBytes; offset++) {
            for (int packets_before : {0, 1, 5, 9}) {
                Bytes read = RandomBytes(packets_before * kPacketLenBytes + offset);
                Append(&read, Capture(Frame(17), df17_mode));
                Append(&read, RandomBytes(11 * kPacketLenBytes - read.size()));
                EXPECT_EQ(FindFrameOffset(read.data(), read.size(), df17_mode), offset)
                    << df17_mode << " " << packets_before;
            }
        }
    }
}

TEST(LR2021FifoAlign, AFrameInPlaceWins) {
    for (bool df17_mode : {false, true}) {
        Bytes read = RandomBytes(2);
        Append(&read, Capture(Frame(17), df17_mode));  // Shifted by 2, then one on the grid.
        Append(&read, RandomBytes(12));
        Append(&read, Capture(Frame(17), df17_mode));
        ASSERT_EQ(read.size() % kPacketLenBytes, 0u);
        EXPECT_EQ(FindFrameOffset(read.data(), read.size(), df17_mode), 0);
    }
}

TEST(LR2021FifoAlign, OnlyWholeFramesCount) {
    for (bool df17_mode : {false, true}) {
        const Bytes c = Capture(Frame(17), df17_mode);
        EXPECT_EQ(FindFrameOffset(c.data(), kPacketLenBytes, df17_mode), 0);
        EXPECT_EQ(FindFrameOffset(c.data(), kPacketLenBytes - 1, df17_mode), kNoFrame);
        EXPECT_EQ(FindFrameOffset(c.data(), 0, df17_mode), kNoFrame);
        Bytes bad = c;
        bad[6] ^= 0x10;
        EXPECT_EQ(FindFrameOffset(bad.data(), bad.size(), df17_mode), kNoFrame);
    }
}

TEST(LR2021FifoAlign, ZerosAndOtherFormatsAreNoFrame) {
    // All zeros has a zero CRC. In MODE_S only extended squitters (DF17, DF18) tell the grid.
    const Bytes zeros(11 * kPacketLenBytes, 0);
    EXPECT_EQ(FindFrameOffset(zeros.data(), zeros.size(), false), kNoFrame);
    EXPECT_EQ(FindFrameOffset(zeros.data(), zeros.size(), true), kNoFrame);
    const Bytes ones(11 * kPacketLenBytes, 0xFF);
    EXPECT_EQ(FindFrameOffset(ones.data(), ones.size(), false), kNoFrame);
    EXPECT_EQ(FindFrameOffset(ones.data(), ones.size(), true), kNoFrame);
    EXPECT_EQ(FindFrameOffset(Frame(18).data(), kPacketLenBytes, false), 0);
    EXPECT_EQ(FindFrameOffset(Frame(20).data(), kPacketLenBytes, false), kNoFrame);
}

TEST(LR2021FifoAlign, StrayBytesInAStream) {
    // A stream of packets, one in ten valid, with 1 to 3 stray bytes put in once, read in chunks of whole packets.
    for (bool df17_mode : {false, true}) {
        for (int stray = 1; stray <= 3; stray++) {
            Bytes stream;
            for (int i = 0; i < 400; i++) {
                if (i == 100) Append(&stream, RandomBytes(stray));
                Append(&stream, i % 10 == 0 ? Capture(Frame(17), df17_mode) : RandomBytes(kPacketLenBytes));
            }
            for (size_t at = 0; at + 154 <= stream.size(); at += 154) {
                const int offset = FindFrameOffset(stream.data() + at, 154, df17_mode);
                if (at + 154 <= 100 * kPacketLenBytes) {
                    EXPECT_TRUE(offset == 0 || offset == kNoFrame);
                } else if (at >= 101 * kPacketLenBytes) {
                    EXPECT_TRUE(offset == stray || offset == kNoFrame);
                }
            }
        }
    }
}
