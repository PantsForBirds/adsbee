#pragma once

// Finds out when the LR2021's RX FIFO is no longer aligned to whole packets.
//
// When replies overlap, the LR2021 now and then leaves 1 to 3 extra bytes in the FIFO, without any FIFO flag. Every
// packet after them is then read out of place and fails its CRC. The frames are still in the byte stream, only at
// another offset, so looking for an extended squitter at every offset shows the shift. Header-only, no SDK, for the
// host tests.

#include <cstdint>

#include "crc.hh"
#include "lr2021_ook_adsb.hh"

class LR2021FifoAlign {
   public:
    static constexpr uint16_t kPacketLenBytes = 14;
    // Look for a shift once this many frames in a row were not valid. From then on it costs about 0.15 ms per FIFO read
    // of 11 packets.
    static constexpr uint32_t kMinFramesWithoutValid = 22;

    static constexpr int kNoFrame = -1;  // No extended squitter so far: nothing known.

    LR2021FifoAlign() {
        uint8_t zeros[kPacketLenBytes + 1] = {};
        for (uint8_t n = 0; n < 16; n++) {
            zeros[0] = n;
            leaving_[0][n] = crc24(zeros, sizeof(zeros));
            zeros[0] = static_cast<uint8_t>(n << 4);
            leaving_[1][n] = crc24(zeros, sizeof(zeros));
        }
        for (uint8_t n = 0; n < kNumTails; n++) {
            valid_capture_[n] = leaving_[0][LR2021OokAdsb::kDF17HeaderBits] ^ crc24(&n, 1);
        }
        for (uint8_t n = 0; n < kNumEarlyTails; n++) {
            valid_early_capture_[n] = leaving_[0][LR2021OokAdsb::kDF17EarlyHeaderBits] ^ crc24(&n, 1);
        }
    }

    // Forgets the bytes seen so far. Call it when the next read does not continue the last one.
    void Reset() {
        for (uint8_t& byte : window_) byte = 0;
        num_bytes_ = 0;
        crc_ = 0;
    }

    // Goes through the next FIFO read: whole packets, in FIFO order. A frame may start in one read and end in the next,
    // as a shifted one does when every read holds a single packet. Returns the offset of an extended squitter from the
    // packet grid: 0 if one is in place, 1 to 13 if the only ones are shifted, or kNoFrame. df17_mode: the captures
    // lack the header bits that the detector used up.
    int FindFrameOffset(const uint8_t* buf, uint16_t len_bytes, bool df17_mode) {
        int found = kNoFrame;
        uint32_t crc = crc_;  // The CRC-24 of the last 14 bytes, updated byte by byte.
        uint16_t place = 0;   // Of the byte on the packet grid.
        for (uint16_t i = 0; i < len_bytes; i++) {
            const uint8_t byte = buf[i];
            const uint8_t leaving = window_[place];
            window_[place] = byte;
            place = place + 1 < kPacketLenBytes ? place + 1 : 0;  // From here on: of the window's first byte.
            // Zeros while the window fills: they add nothing.
            crc = crc24(&byte, 1, crc) ^ leaving_[0][leaving & 0xF] ^ leaving_[1][leaving >> 4];
            if (num_bytes_ < kPacketLenBytes && ++num_bytes_ < kPacketLenBytes) {
                continue;
            }
            if (df17_mode ? crc != valid_capture_[byte & (kNumTails - 1)] &&
                                crc != valid_early_capture_[byte & (kNumEarlyTails - 1)]
                          : crc != 0 || (window_[place] >> 3 != 17 && window_[place] >> 3 != 18)) {
                continue;
            }
            if (place == 0) {
                found = 0;
            } else if (found == kNoFrame) {
                found = place;
            }
        }
        crc_ = crc;
        return found;
    }

   private:
    // A byte that leaves the window has gone through 14 more CRC steps, so its share is the CRC of that byte and 14
    // zeros. Shares add up (XOR), so 16 entries for each half of a byte do.
    uint32_t leaving_[2][16];
    // DF17 mode: the CRC of a valid frame's capture, by its last bits. The frame is the header bits and the capture
    // without as many bits at its end, which came after the frame.
    static constexpr uint8_t kNumTails = 1u << LR2021OokAdsb::kDF17HeaderLenBits;
    uint32_t valid_capture_[kNumTails];
    // The same for a capture that started one bit early.
    static constexpr uint8_t kNumEarlyTails = 1u << LR2021OokAdsb::kDF17EarlyHeaderLenBits;
    uint32_t valid_early_capture_[kNumEarlyTails];
    uint8_t window_[kPacketLenBytes] = {};  // The last 14 bytes, each at its place on the packet grid.
    uint8_t num_bytes_ = 0;
    uint32_t crc_ = 0;
};
