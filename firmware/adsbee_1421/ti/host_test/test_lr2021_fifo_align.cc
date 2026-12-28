// Finding shifted packets in a FIFO read (lr2021_fifo_align.hh).
#include <random>
#include <vector>

#include "crc.hh"
#include "gtest/gtest.h"
#include "lr2021_fifo_align.hh"

static constexpr int kNoFrame = LR2021FifoAlign::kNoFrame;
static constexpr uint16_t kPacketLenBytes = LR2021FifoAlign::kPacketLenBytes;

using Bytes = std::vector<uint8_t>;

// One read on its own.
static int FindFrameOffset(const uint8_t* buf, uint16_t len_bytes, bool df17_mode) {
    LR2021FifoAlign align;
    return align.FindFrameOffset(buf, len_bytes, df17_mode);
}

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

// What the FIFO holds for a frame: all of it, or without its header bits and as many random bits after it (DF17 mode;
// one bit less when the capture started early).
static Bytes Capture(const Bytes& frame, bool df17_mode, bool early = false) {
    if (!df17_mode) return frame;
    const int skip = early ? LR2021OokAdsb::kDF17EarlyHeaderLenBits : LR2021OokAdsb::kDF17HeaderLenBits;
    Bytes c(kPacketLenBytes);
    for (int i = 0; i < kPacketLenBytes; i++) {
        const uint8_t next = i + 1 < kPacketLenBytes ? frame[i + 1] : static_cast<uint8_t>(rng());
        c[i] = static_cast<uint8_t>(frame[i] << skip | next >> (8 - skip));
    }
    return c;
}

static void Append(Bytes* a, const Bytes& b) { a->insert(a->end(), b.begin(), b.end()); }

TEST(LR2021FifoAlign, FindsAFrameAtEveryOffset) {
    for (bool df17_mode : {false, true}) {
        for (int offset = 0; offset < kPacketLenBytes; offset++) {
            for (int packets_before : {0, 1, 5, 9}) {
                Bytes read = RandomBytes(packets_before * kPacketLenBytes + offset);
                Append(&read, Capture(Frame(17 + packets_before % 2), df17_mode, offset % 3 == 0));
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

// A stream of packets, one in ten valid, with stray bytes put in before packet stray_at.
static Bytes Stream(int num_packets, int stray, int stray_at, bool df17_mode) {
    Bytes stream;
    for (int i = 0; i < num_packets; i++) {
        if (i == stray_at) Append(&stream, RandomBytes(stray));
        Append(&stream, i % 10 == 0 ? Capture(Frame(17), df17_mode) : RandomBytes(kPacketLenBytes));
    }
    return stream;
}

TEST(LR2021FifoAlign, StrayBytesInAStream) {
    // Reads of 1 to 18 packets. With one packet a read, a shifted frame is always split over two reads.
    static constexpr int kStrayAt = 100;
    for (bool df17_mode : {false, true}) {
        for (int stray = 1; stray <= 13; stray++) {
            for (int packets_per_read : {1, 2, 11, 18}) {
                const Bytes stream = Stream(400, stray, kStrayAt, df17_mode);
                const size_t len = packets_per_read * kPacketLenBytes;
                LR2021FifoAlign align;
                int num_in_place = 0, num_shifted = 0;
                for (size_t at = 0; at + len <= stream.size(); at += len) {
                    const int offset = align.FindFrameOffset(stream.data() + at, len, df17_mode);
                    if (at + len <= kStrayAt * kPacketLenBytes) {
                        EXPECT_TRUE(offset == 0 || offset == kNoFrame);
                        num_in_place += offset == 0;
                    } else if (at >= (kStrayAt + 1) * kPacketLenBytes) {
                        EXPECT_TRUE(offset == stray || offset == kNoFrame);
                        num_shifted += offset == stray;
                    }
                }
                // Every read with a valid frame's end in it finds it: one frame in ten packets.
                EXPECT_GE(num_in_place, packets_per_read < 10 ? 9 : 5) << packets_per_read;
                EXPECT_GE(num_shifted, packets_per_read < 10 ? 28 : 15) << packets_per_read << " " << stray;
            }
        }
    }
}

TEST(LR2021FifoAlign, ResetForgetsTheBytesBefore) {
    const Bytes stream = Stream(2, 5, 0, false);  // Five stray bytes, then a valid frame over two reads.
    LR2021FifoAlign align;
    EXPECT_EQ(align.FindFrameOffset(stream.data(), kPacketLenBytes, false), kNoFrame);
    EXPECT_EQ(align.FindFrameOffset(stream.data() + kPacketLenBytes, kPacketLenBytes, false), 5);
    align.Reset();
    EXPECT_EQ(align.FindFrameOffset(stream.data(), kPacketLenBytes, false), kNoFrame);
    align.Reset();
    EXPECT_EQ(align.FindFrameOffset(stream.data() + kPacketLenBytes, kPacketLenBytes, false), kNoFrame);
}
