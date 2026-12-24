// ADSBee 1421 PacketDecoder: one and two bit correction and forwarding of address-parity frames. The aircraft
// dictionary's track checks for corrected frames are shared with the ADSBee 1090 and tested in its host tests.
#include <cstring>
#include <memory>
#include <random>
#include <vector>

#include "crc.hh"
#include "gtest/gtest.h"
#include "lr2021_ook_adsb.hh"
#include "packet_decoder.hh"
#include "settings.hh"

SettingsManager settings_manager;  // PacketDecoder::DecodeOne reads the log level.

// A 112-bit frame with downlink format df, random contents and parity = CRC ^ icao (icao = 0 for CRC-only formats).
// 56-bit formats get noise after their parity, since the LR2021 always captures 112 bits.
static RawModeSPacket MakeCapture(uint16_t df, std::mt19937& rng, uint32_t icao = 0) {
    const uint16_t len_bytes = df < 16 ? RawModeSPacket::kSquitterPacketLenBytes
                                       : RawModeSPacket::kExtendedSquitterPacketLenBytes;
    uint8_t bytes[RawModeSPacket::kExtendedSquitterPacketLenBytes];
    for (uint8_t& b : bytes) b = rng() & 0xFF;
    bytes[0] = static_cast<uint8_t>((df << 3) | (bytes[0] & 0b111));
    const uint32_t parity = crc24(bytes, len_bytes - 3) ^ icao;
    bytes[len_bytes - 3] = parity >> 16;
    bytes[len_bytes - 2] = (parity >> 8) & 0xFF;
    bytes[len_bytes - 1] = parity & 0xFF;
    uint32_t words[RawModeSPacket::kMaxPacketLenWords32] = {0};
    for (uint16_t i = 0; i < RawModeSPacket::kExtendedSquitterPacketLenBytes; i++) {
        words[i / 4] |= uint32_t(bytes[i]) << (24 - 8 * (i % 4));
    }
    return RawModeSPacket(words, RawModeSPacket::kExtendedSquitterPacketNumWords32);
}

static RawModeSPacket FlipBit(const RawModeSPacket& raw, uint16_t i) {
    RawModeSPacket flipped = raw;
    flip_bit(flipped.buffer, i);
    return flipped;
}

static bool SameBuffer(const RawModeSPacket& a, const RawModeSPacket& b) {
    return a.buffer_len_bytes == b.buffer_len_bytes && memcmp(a.buffer, b.buffer, sizeof(a.buffer)) == 0;
}

class PacketDecoderTest : public ::testing::Test {
   protected:
    // Decodes one capture and returns how many packets came out (into out, the last one).
    int Decode(const RawModeSPacket& capture, bool df17_mode, DecodedModeSPacket& out) {
        RawModeSPacket raw = capture;
        decoder->DecodeOne(raw, df17_mode);
        int num_out = 0;
        while (decoder->decoded_mode_s_packet_out_queue.Dequeue(out)) num_out++;
        return num_out;
    }

    std::unique_ptr<PacketDecoder> decoder = std::make_unique<PacketDecoder>();
};

// DF 17/18: every single-bit error outside the DF field is corrected. DF field errors never are: the frame is dropped,
// or forwarded unchanged if it became an address-parity format.
TEST_F(PacketDecoderTest, CorrectsDF17AndDF18OutsideTheDFField) {
    std::mt19937 rng(1421);
    for (uint16_t df : {17, 18}) {
        for (bool df17_mode : {false, true}) {
            const RawModeSPacket frame = MakeCapture(df, rng);
            for (uint16_t i = 0; i < RawModeSPacket::kExtendedSquitterPacketLenBits; i++) {
                const uint32_t fixed_before = decoder->bitflips_fixed_count;
                DecodedModeSPacket out;
                const int num_out = Decode(FlipBit(frame, i), df17_mode, out);
                if (i < DecodedModeSPacket::kDFNumBits) {
                    EXPECT_EQ(decoder->bitflips_fixed_count, fixed_before) << "DF " << df << " bit " << i;
                    if (num_out > 0) {
                        EXPECT_FALSE(out.is_valid) << "DF " << df << " bit " << i;
                        EXPECT_TRUE(out.is_address_parity) << "DF " << df << " bit " << i;
                        EXPECT_TRUE(SameBuffer(out.raw, FlipBit(frame, i))) << "DF " << df << " bit " << i;
                    }
                } else {
                    ASSERT_EQ(num_out, 1) << "DF " << df << " bit " << i << " df17_mode " << df17_mode;
                    EXPECT_EQ(decoder->bitflips_fixed_count, fixed_before + 1) << "DF " << df << " bit " << i;
                    EXPECT_TRUE(out.is_valid) << "DF " << df << " bit " << i;
                    EXPECT_EQ(out.num_corrected_bits, 1) << "DF " << df << " bit " << i;
                    EXPECT_TRUE(SameBuffer(out.raw, frame)) << "DF " << df << " bit " << i;
                }
            }
        }
    }
}

// The same for what DF17 mode captures, in place and one bit early: DF17 stays DF17 and DF18 stays DF18, with every
// CA / CF value in use and with two wrong bits as well.
TEST_F(PacketDecoderTest, CorrectsDF17ModeCaptures) {
    std::mt19937 rng(18);
    for (uint16_t df : {17, 18}) {
        for (uint32_t ca_cf : df == 17 ? std::vector<uint32_t>{0, 4, 5, 6, 7} : std::vector<uint32_t>{0, 1, 2, 5, 6}) {
            for (bool early : {false, true}) {
                uint32_t words[RawModeSPacket::kMaxPacketLenWords32];
                RawModeSPacket frame = MakeCapture(df, rng);
                // Another CA / CF: put the parity right again.
                frame.buffer[0] = (frame.buffer[0] & 0xF8FFFFFF) | ca_cf << 24;
                uint8_t bytes[RawModeSPacket::kExtendedSquitterPacketLenBytes];
                WordBufferToByteBuffer(frame.buffer, bytes, sizeof(bytes));
                const uint32_t parity = crc24(bytes, sizeof(bytes) - 3);
                frame.buffer[2] = (frame.buffer[2] & 0xFFFFFF00) | parity >> 16;
                frame.buffer[3] = parity << 16;

                const uint16_t skip =
                    early ? LR2021OokAdsb::kDF17EarlyHeaderLenBits : LR2021OokAdsb::kDF17HeaderLenBits;
                for (uint16_t i = DecodedModeSPacket::kDFNumBits; i < 112; i++) {
                    for (uint16_t j : {i, static_cast<uint16_t>(5 + rng() % 107)}) {  // The same bit: one wrong bit.
                        RawModeSPacket sent = FlipBit(frame, i);
                        if (j != i) sent = FlipBit(sent, j);
                        sent.buffer[3] |= rng() & 0xFFFF;  // After the frame: anything.
                        uint8_t capture[16] = {};
                        for (uint16_t k = 0; k < 112; k++) {
                            const uint16_t bit = k + skip;
                            capture[k / 8] |= ((sent.buffer[bit / 32] >> (31 - bit % 32)) & 1u) << (7 - k % 8);
                        }
                        LR2021OokAdsb::ReconstructDF17Frame(capture, 14, words, RawModeSPacket::kMaxPacketLenWords32);
                        DecodedModeSPacket out;
                        ASSERT_EQ(
                            Decode(RawModeSPacket(words, RawModeSPacket::kExtendedSquitterPacketNumWords32), true, out),
                            1)
                            << "DF " << df << " CA/CF " << ca_cf << " early " << early << " bits " << i << ", " << j;
                        EXPECT_TRUE(out.is_valid);
                        EXPECT_EQ(out.num_corrected_bits, i == j ? 1 : 2);
                        EXPECT_EQ(out.downlink_format, df);
                        EXPECT_EQ(memcmp(out.raw.buffer, frame.buffer, 12), 0);
                        EXPECT_EQ(out.raw.buffer[3] >> 16, frame.buffer[3] >> 16);
                    }
                }
            }
        }
    }
}

// Other 112-bit formats (DF 19, 22, 24) with a bit error are dropped, never corrected.
TEST_F(PacketDecoderTest, DropsOtherExtendedFormatsWithBitErrors) {
    std::mt19937 rng(19);
    for (uint16_t df : {19, 22, 24}) {
        const RawModeSPacket frame = MakeCapture(df, rng);
        for (uint16_t i = DecodedModeSPacket::kDFNumBits; i < RawModeSPacket::kExtendedSquitterPacketLenBits; i++) {
            DecodedModeSPacket out;
            EXPECT_EQ(Decode(FlipBit(frame, i), false, out), 0) << "DF " << df << " bit " << i;
        }
    }
    EXPECT_EQ(decoder->bitflips_fixed_count, 0u);
}

// Address-parity formats are forwarded as received, bit error or not, for the aircraft dictionary to confirm.
// 56-bit formats are trimmed first.
TEST_F(PacketDecoderTest, ForwardsAddressParityFramesUnchanged) {
    std::mt19937 rng(20);
    const uint32_t icao = 0xA1B2C3;
    for (uint16_t df : {0, 4, 5, 16, 20, 21}) {
        const RawModeSPacket capture = MakeCapture(df, rng, icao);
        for (int i = -1; i < 112; i++) {
            if (df < 16 && i >= 56) break;
            // i = -1: no bit error. The DF field is left alone here: errors there make other formats.
            if (i >= 0 && i < DecodedModeSPacket::kDFNumBits) continue;
            const RawModeSPacket received = i < 0 ? capture : FlipBit(capture, i);
            DecodedModeSPacket out;
            ASSERT_EQ(Decode(received, false, out), 1) << "DF " << df << " bit " << i;
            EXPECT_TRUE(out.is_address_parity) << "DF " << df << " bit " << i;
            EXPECT_FALSE(out.is_valid) << "DF " << df << " bit " << i;
            EXPECT_EQ(out.downlink_format, df);
            if (i < 0) {
                EXPECT_EQ(out.icao_address, icao) << "DF " << df;
            }
            RawModeSPacket expected = received;
            if (df < 16) {
                expected = RawModeSPacket(expected.buffer, RawModeSPacket::kSquitterPacketNumWords32);
            }
            EXPECT_TRUE(SameBuffer(out.raw, expected)) << "DF " << df << " bit " << i;
        }
    }
    EXPECT_EQ(decoder->bitflips_fixed_count, 0u);
}

// DF 17/18: every two bit error outside the DF field is corrected and marked for the dictionary's track check.
TEST_F(PacketDecoderTest, CorrectsTwoBitErrorsOutsideTheDFField) {
    std::mt19937 rng(2);
    for (uint16_t df : {17, 18}) {
        const RawModeSPacket frame = MakeCapture(df, rng);
        for (uint16_t i = 0; i < RawModeSPacket::kExtendedSquitterPacketLenBits; i++) {
            for (uint16_t j = i + 1; j < RawModeSPacket::kExtendedSquitterPacketLenBits; j++) {
                DecodedModeSPacket out;
                const int num_out = Decode(FlipBit(FlipBit(frame, i), j), false, out);
                if (i < DecodedModeSPacket::kDFNumBits) {
                    // Errors in the DF field are never corrected.
                    if (num_out > 0) {
                        EXPECT_FALSE(out.is_valid) << "DF " << df << " bits " << i << ", " << j;
                    }
                    continue;
                }
                ASSERT_EQ(num_out, 1) << "DF " << df << " bits " << i << ", " << j;
                EXPECT_TRUE(out.is_valid) << "DF " << df << " bits " << i << ", " << j;
                EXPECT_EQ(out.num_corrected_bits, 2) << "DF " << df << " bits " << i << ", " << j;
                EXPECT_TRUE(SameBuffer(out.raw, frame)) << "DF " << df << " bits " << i << ", " << j;
            }
        }
    }
    const uint32_t num_pairs = (112 - 5) * (112 - 6) / 2;
    EXPECT_EQ(decoder->two_bit_fixed_count, 2 * num_pairs);
    EXPECT_EQ(decoder->bitflips_fixed_count, 0u);
}

// Two bit searches are skipped while raw packets wait or the receiver is busy, and counted. One bit fixes still happen.
TEST_F(PacketDecoderTest, SkipsTwoBitSearchesWhenBehind) {
    std::mt19937 rng(3);
    const RawModeSPacket frame = MakeCapture(17, rng);
    for (uint16_t i = 0; i < PacketDecoder::kMaxBacklogForTwoBitCorrection; i++) {
        decoder->raw_mode_s_packet_queue.Enqueue(frame);
    }
    DecodedModeSPacket out;
    EXPECT_EQ(Decode(FlipBit(FlipBit(frame, 40), 90), false, out), 0);
    EXPECT_EQ(decoder->two_bit_corrections_skipped, 1u);
    EXPECT_EQ(decoder->two_bit_fixed_count, 0u);
    ASSERT_EQ(Decode(FlipBit(frame, 40), false, out), 1);
    EXPECT_TRUE(out.is_valid);

    RawModeSPacket waiting;
    decoder->raw_mode_s_packet_queue.Dequeue(waiting);  // Now below the limit.
    ASSERT_EQ(Decode(FlipBit(FlipBit(frame, 40), 90), false, out), 1);
    EXPECT_TRUE(out.is_valid);
    EXPECT_EQ(decoder->two_bit_corrections_skipped, 1u);
    EXPECT_EQ(decoder->two_bit_fixed_count, 1u);

    decoder->receiver_busy = true;
    EXPECT_EQ(Decode(FlipBit(FlipBit(frame, 40), 90), false, out), 0);
    EXPECT_EQ(decoder->two_bit_corrections_skipped, 2u);
}

// Other 112 bit formats are never corrected, with two bit errors either.
TEST_F(PacketDecoderTest, DropsOtherExtendedFormatsWithTwoBitErrors) {
    std::mt19937 rng(22);
    for (uint16_t df : {19, 22, 24}) {
        const RawModeSPacket frame = MakeCapture(df, rng);
        for (uint16_t i = DecodedModeSPacket::kDFNumBits; i < RawModeSPacket::kExtendedSquitterPacketLenBits; i += 7) {
            DecodedModeSPacket out;
            EXPECT_EQ(Decode(FlipBit(FlipBit(frame, i), 111 - i / 2), false, out), 0) << "DF " << df << " bit " << i;
        }
    }
    EXPECT_EQ(decoder->two_bit_fixed_count, 0u);
}
