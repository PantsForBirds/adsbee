#pragma once

// Finds out when the LR2021's RX FIFO is no longer aligned to whole packets.
//
// When replies overlap, the LR2021 now and then leaves 1 to 3 extra bytes in the FIFO, without any FIFO flag. Every
// packet after them is then read out of place and fails its CRC. A whole extended squitter is still in the FIFO, only
// at another offset, so looking for one at every offset shows the shift. Header-only, no SDK, for the host tests.

#include <cstdint>

#include "crc.hh"
#include "lr2021_ook_adsb.hh"

namespace LR2021FifoAlign {

static constexpr uint16_t kPacketLenBytes = 14;
// Look for a shift once this many frames in a row were not valid. A few dozen microseconds per FIFO read from then on.
static constexpr uint32_t kMinFramesWithoutValid = 22;

static constexpr int kNoFrame = -1;  // No whole extended squitter in the read: nothing known.

// Offset of an extended squitter in a FIFO read from the packet grid: 0 if one is in place, 1 to 13 if the only ones are
// shifted, or kNoFrame. The read starts on the grid. df17_mode: the captures lack the four header bits the detector used.
inline int FindFrameOffset(const uint8_t* buf, uint16_t len_bytes, bool df17_mode) {
    // The CRC-24 of the last 14 bytes, updated byte by byte: a byte that leaves the window has gone through 14 more
    // steps, so its share is the CRC of that byte and 14 zeros. Shares add up (XOR), so 16 + 16 entries do.
    static uint32_t leaving[2][16];
    static uint32_t header_crc;  // The share of the four header bits, 14 bytes ahead of the capture's last nibble.
    if (header_crc == 0) {
        uint8_t zeros[kPacketLenBytes + 1] = {};
        for (uint8_t n = 0; n < 16; n++) {
            zeros[0] = n;
            leaving[0][n] = crc24(zeros, sizeof(zeros));
            zeros[0] = static_cast<uint8_t>(n << 4);
            leaving[1][n] = crc24(zeros, sizeof(zeros));
        }
        header_crc = leaving[0][LR2021OokAdsb::kDF17HeaderBits];
    }
    int found = kNoFrame;
    uint32_t crc = 0;
    for (uint16_t i = 0; i < len_bytes; i++) {
        crc = crc24(buf + i, 1, crc);
        if (i >= kPacketLenBytes) {
            const uint8_t out = buf[i - kPacketLenBytes];
            crc ^= leaving[0][out & 0xF] ^ leaving[1][out >> 4];
        }
        if (i + 1 < kPacketLenBytes) {
            continue;
        }
        const uint16_t start = i + 1 - kPacketLenBytes;
        if (df17_mode) {
            // The frame is the header bits and the first 108 bits of the capture; its last 4 bits are not part of it.
            const uint8_t beyond = buf[i] & 0xF;
            if (crc != (header_crc ^ crc24(&beyond, 1))) {
                continue;
            }
        } else if (crc != 0 || (buf[start] >> 3 != 17 && buf[start] >> 3 != 18)) {
            continue;
        }
        const int offset = start % kPacketLenBytes;
        if (offset == 0) {
            return 0;
        }
        if (found == kNoFrame) {
            found = offset;
        }
    }
    return found;
}

}  // namespace LR2021FifoAlign
