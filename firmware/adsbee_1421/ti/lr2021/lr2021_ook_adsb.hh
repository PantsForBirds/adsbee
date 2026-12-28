#pragma once

// LR2021 on-off keying (OOK) detector patterns and automatic gain control (AGC) settings for Mode S. Header-only
// with no SDK dependencies, so the host tests can check the pattern math.
//
// Mode S: 16 preamble chips of 0.5 us (pulses at chips 0, 2, 7 and 9), then data bits of two chips each
// (1 -> "10", 0 -> "01").
//
// Detector patterns are LSB-first (bit 0 is the first chip received) and their first two chips must differ
// (datasheet §16.3.8). A pattern ending at chip 15 makes the capture start at the first data bit.

#include <cstdint>

#include "crc.hh"
#include "mlat/mlat_pairing.hh"
#include "mode_s_bit_errors.hh"

namespace LR2021OokAdsb {

static constexpr uint16_t kPreambleNumChips = 16;
// Preamble chips 0-15, LSB-first.
static constexpr uint16_t kPreambleChips = 0b0000001010000101;

// Detector pattern made of preamble chips first_chip..last_chip (LSB-first).
constexpr uint16_t PreambleChipsPattern(uint16_t first_chip, uint16_t last_chip) {
    return static_cast<uint16_t>((kPreambleChips >> first_chip) & ((1u << (last_chip - first_chip + 1)) - 1u));
}

// True if the pattern of preamble chips first_chip..last_chip starts with a transition (01 or 10), as
// SetOokDetector requires.
constexpr bool PreambleChipsPatternIsValid(uint16_t first_chip, uint16_t last_chip) {
    return last_chip < kPreambleNumChips && first_chip < last_chip &&
           (((kPreambleChips >> first_chip) & 1u) != ((kPreambleChips >> (first_chip + 1)) & 1u));
}

// MODE_S detector: the whole preamble (chips 0-15).
static constexpr uint16_t kModeSPatternFirstChip = 0;
static constexpr uint16_t kModeSPatternLastChip = 15;
static constexpr uint16_t kModeSPattern = PreambleChipsPattern(kModeSPatternFirstChip, kModeSPatternLastChip);
static constexpr uint8_t kModeSPatternLenChips = kModeSPatternLastChip - kModeSPatternFirstChip + 1;

static_assert(kModeSPattern == 0x0285, "Standard pattern must match the Semtech ADS-B pattern 0x285.");
static_assert(PreambleChipsPatternIsValid(kModeSPatternFirstChip, kModeSPatternLastChip),
              "Standard pattern must start with a transition.");

// DF17 mode receives extended squitters only: DF17 and DF18. The detector looks for preamble chips 0-13; chips 14 and
// 15 (quiet) and the first three downlink format (DF) bits, 100, are the LR2021's sync word, as raw chips. The LR2021
// drops a reply that doesn't match and looks for the next preamble about 20 us after the reply began, instead of
// capturing 112 bits of it. The quiet chips keep the sync word from matching inside the data of other replies: "00" at
// that place never occurs in data. DF16 and DF19 share the bits; the decoder drops them.
static constexpr uint8_t kDF17DetectorLenChips = 14;
static constexpr uint8_t kDF17HeaderBits = 0b100;  // MSB first.
static constexpr uint8_t kDF17HeaderLenBits = 3;
// Chips of the sync word, first chip in the highest bit: the rest of the preamble, then the header bits.
constexpr uint32_t DF17SyncWord() {
    uint32_t chips = 0;
    for (uint8_t i = kDF17DetectorLenChips; i < kPreambleNumChips; i++) {
        chips = chips << 1 | ((kPreambleChips >> i) & 1u);
    }
    for (uint8_t i = 0; i < kDF17HeaderLenBits; i++) {
        chips = chips << 2 | (((kDF17HeaderBits >> (kDF17HeaderLenBits - 1 - i)) & 1u) ? 0b10u : 0b01u);
    }
    return chips;
}
static constexpr uint8_t kDF17SyncWordLenChips = kPreambleNumChips - kDF17DetectorLenChips + 2 * kDF17HeaderLenBits;
static_assert(DF17SyncWord() == 0b00100101 && kDF17SyncWordLenChips == 8, "Quiet chips 14 and 15, then DF bits 100.");

// About a third of the captures start one bit early, with the last header bit. Their frames need one header bit less.
static constexpr uint8_t kDF17EarlyHeaderBits = kDF17HeaderBits >> 1;
static constexpr uint8_t kDF17EarlyHeaderLenBits = kDF17HeaderLenBits - 1;

// MLAT capture timer count at message bit 0, from the sync event's count. The event comes where the detector and the
// sync word end: right at bit 0 in MODE_S, after the header bits (1 us each) in DF17 mode, in early captures too.
constexpr uint64_t MessageStartTicks(uint64_t sync_event_ticks, bool df17_mode) {
    return sync_event_ticks - (df17_mode ? kDF17HeaderLenBits * MlatTimebase::kTicksPerUs : 0);
}

// Header bits, then a capture, as 32-bit words, MSB first (RawModeSPacket layout). Bits past the end are 0.
inline void PrependHeader(const uint8_t* capture, uint16_t capture_len_bytes, uint8_t header, uint8_t header_len_bits,
                          uint32_t* words, uint16_t num_words) {
    uint32_t prev = static_cast<uint32_t>(header) << (32 - header_len_bits);
    for (uint16_t k = 0; k < num_words; k++) {
        uint32_t w = 0;  // Capture bytes 4k .. 4k+3, MSB first; 0 past the end of the capture.
        for (uint16_t b = 0; b < 4; b++) {
            const uint16_t i = static_cast<uint16_t>(4 * k + b);
            if (i < capture_len_bytes) w |= static_cast<uint32_t>(capture[i]) << (24 - 8 * b);
        }
        words[k] = prev | (w >> header_len_bits);
        prev = w << (32 - header_len_bits);
    }
}

// CRC-24 of a 112-bit frame's data, XOR its parity: 0 for a valid extended squitter.
inline uint32_t FrameSyndrome(const uint32_t* words) {
    uint8_t bytes[14];
    for (uint8_t i = 0; i < sizeof(bytes); i++) bytes[i] = static_cast<uint8_t>(words[i / 4] >> (24 - 8 * (i % 4)));
    return crc24_syndrome(bytes, sizeof(bytes));
}

static constexpr uint8_t kDFNumBits = 5;
static constexpr uint8_t kMaxCorrectableBits = 2;

// Corrects a frame's wrong bits, none of them in the DF field. Returns how many there were: 0 to kMaxCorrectableBits,
// or one more for a frame that can't be corrected.
inline uint16_t CorrectFrame(uint32_t* words) {
    const uint32_t syndrome = FrameSyndrome(words);
    if (syndrome == 0) return 0;
    uint16_t bits[kMaxCorrectableBits];
    const uint16_t num_bits =
        ModeSBitErrors::MayBeOneOrTwoBitError(syndrome)
            ? ModeSBitErrors::Find(syndrome, ModeSBitErrors::kFrameLenBits, kDFNumBits, kMaxCorrectableBits, bits)
            : 0;
    for (uint16_t i = 0; i < num_bits; i++) words[bits[i] / 32] ^= 0x80000000u >> (bits[i] % 32);
    return num_bits > 0 ? num_bits : kMaxCorrectableBits + 1;
}

// A capture that starts with 010 is an early DF18, or a DF17 in place whose first capability (CA) bit reads 0. Returns
// true for the early DF18: the reading with fewer wrong bits wins, and DF17 in a tie.
inline bool IsEarlyDF18(const uint8_t* capture, uint16_t capture_len_bytes) {
    uint32_t frame[4];
    PrependHeader(capture, capture_len_bytes, kDF17EarlyHeaderBits, kDF17EarlyHeaderLenBits, frame, 4);
    const uint16_t early_wrong_bits = CorrectFrame(frame);
    if (early_wrong_bits == 0) return true;
    PrependHeader(capture, capture_len_bytes, kDF17HeaderBits, kDF17HeaderLenBits, frame, 4);
    const uint16_t wrong_bits = CorrectFrame(frame);
    const uint8_t ca = (frame[0] >> 24) & 0b111;
    const bool is_df17 =
        wrong_bits <= kMaxCorrectableBits && (ca == 0 || ca >= 4 || wrong_bits == 0);  // CA 1-3: unused.
    return !is_df17 || early_wrong_bits < wrong_bits;
}

// Rebuilds a DF17-mode capture into the 112-bit frame. Returns true for a capture that started one bit early.
inline bool ReconstructDF17Frame(const uint8_t* capture, uint16_t capture_len_bytes, uint32_t* words,
                                 uint16_t num_words) {
    // DF17 goes on with 01 and DF18 with 10. An early capture has the last header bit, a 0, in front of that.
    const uint8_t start = capture[0] >> 5;
    const bool early = start == 0b001 || (start == 0b010 && IsEarlyDF18(capture, capture_len_bytes));
    PrependHeader(capture, capture_len_bytes, early ? kDF17EarlyHeaderBits : kDF17HeaderBits,
                  early ? kDF17EarlyHeaderLenBits : kDF17HeaderLenBits, words, num_words);
    return early;
}

// The LR2021 rejects odd-length detector patterns (CMD_PERR), which leaves the receiver unconfigured.
static_assert(kModeSPatternLenChips % 2 == 0 && kDF17DetectorLenChips % 2 == 0,
              "Detector patterns must have an even number of chips.");

// The receiver runs at a fixed gain step (AGC off); 13 is the highest. The AGC would cut the gain during the preamble
// of a strong packet, and the detector needs the whole preamble.
static constexpr uint8_t kDefaultGainStep = 13;

// SetAgcGainManual step: kDefaultGainStep unless a manual gain is set.
constexpr uint8_t GainStep(uint8_t agc_gain) { return agc_gain == 0 ? kDefaultGainStep : agc_gain; }

// Undocumented front-end register (found by bench testing). Bits 7:0 select how the receiver reacts to a strong
// input: the chip default 0x75 runs the AGC and blanks the demodulator while the ADC saturates; 0x18 turns both off,
// so a fixed high gain still decodes pulses that saturate the ADC.
static constexpr uint32_t kFrontEndRegAddr = 0xF30150;
static constexpr uint32_t kFrontEndModeMask = 0x000000FF;
static constexpr uint8_t kFrontEndModeNoSaturationBlanking = 0x18;

// OOK clock recovery: the receiver follows the sender's bit rate during a packet. The standards allow a bit rate about
// 420 ppm off. Undocumented, measured on the bench:
//   kChipDefault: follows bit rates up to about 2 % off, at the cost of about 1 dB of sensitivity.
//   kGentle: nothing lost up to 3,000 ppm, sensitivity within 0.2 dB of kOff. Not for DF17 mode: the LR2021 checks the
//            sync word before this setting has settled, and drops packets.
//   kOff: the best sensitivity, but half of the strong 112-bit replies are lost at about 2,200 ppm.
// SetPacketType undoes kGentle, so the receiver setup writes the setting after it.
enum class OokClockRecovery : uint8_t { kOff, kGentle, kChipDefault };

// The setting of each preamble mode.
static constexpr OokClockRecovery kModeSClockRecovery = OokClockRecovery::kGentle;
static constexpr OokClockRecovery kDF17ClockRecovery = OokClockRecovery::kOff;

// The clock recovery register. Semtech doesn't document it. This is what we measured on the bench, changing
// one bit of the default at a time:
//
//   Bits    Default   kGentle   What it does
//   31      1         1         1 = follow the sender's bit rate, 0 = don't (kOff).
//   30:16   0         0         Unknown. A written 1 isn't kept, so we leave these bits alone.
//   15:12   0100      0100      Probably how strongly it follows. 0000 = same as bit 31 off; 0001, 0010 still follow.
//   11      0         1         1 = calmer: noise pulls the bit clock around less, so weak packets are received better.
//   10      1         1         0 = weak packets are received worse.
//   9:8     00        00        No clear effect.
//   7       0         1         1 = calmer, like bit 11. Both together are better than either one.
//   6:5     00        00        1 = calmer too. Not needed with bits 11 and 7 on.
//   4       1         1         0 = weak packets are received worse.
//   3       0         0         1 = weak packets are received much worse.
//   2:0     101       101       No clear effect.
//
// The effects are measured. How the chip works inside, and which bits belong together as one number, is not known.
// "Default" is the value after SetPacketType(OOK).
static constexpr uint32_t kClockRecoveryRegAddr = 0xF30E20;
static constexpr uint32_t kClockRecoveryEnable = 1u << 31;
static constexpr uint32_t kClockRecoveryStrengthDefault = 0b0100u << 12;
static constexpr uint32_t kClockRecoveryCalmBit11 = 1u << 11;
static constexpr uint32_t kClockRecoveryCalmBit7 = 1u << 7;
static constexpr uint32_t kClockRecoveryOtherBitsDefault = 1u << 10 | 1u << 4 | 0b101u;

// The bits we write: 31 and 15:0.
static constexpr uint32_t kClockRecoveryMask = kClockRecoveryEnable | 0x0000FFFFu;

constexpr uint32_t ClockRecoveryReg(OokClockRecovery clock_recovery) {
    constexpr uint32_t kDefaultBits = kClockRecoveryStrengthDefault | kClockRecoveryOtherBitsDefault;
    switch (clock_recovery) {
        case OokClockRecovery::kOff:
            return kDefaultBits;  // Bit 31 off, the rest as in the chip's default.
        case OokClockRecovery::kGentle:
            return kClockRecoveryEnable | kDefaultBits | kClockRecoveryCalmBit11 | kClockRecoveryCalmBit7;
        case OokClockRecovery::kChipDefault:
            break;
    }
    return kClockRecoveryEnable | kDefaultBits;
}
static_assert(ClockRecoveryReg(OokClockRecovery::kOff) == 0x00004415);
static_assert(ClockRecoveryReg(OokClockRecovery::kGentle) == 0x80004C95);
static_assert(ClockRecoveryReg(OokClockRecovery::kChipDefault) == 0x80004415);

// OOK detection threshold: the detector looks for a preamble only above this level. The chip sets it from the receive
// bandwidth, -105 dBm for our 3,076 kHz. Semtech's public driver can override it, in 1 dB steps, with
// lr20xx_workarounds_ook_set_detection_threshold_level(): the same register and encoding.
//
// 1 dB lower more than makes up for what the front end calibration costs. Measured with calibration, MODE_S preamble:
// 50 % of single messages 0.5 dB further down (0.3 dB further than without calibration at -105 dBm), and about 10 %
// more messages on a live antenna. Among many strong replies 39 % of the messages come in instead of 40 %.
//
// Don't go lower without measuring: noise alone starts to fill the FIFO. Without any signal, 100 captures a minute came
// at -109 dBm on one module and at -111 dBm on another. At -106 dBm there were no more than at -105 dBm.
static constexpr int8_t kDetectionThresholdDbm = -106;
static constexpr uint32_t kDetectionThresholdRegAddr = 0xF30E14;
static constexpr uint32_t kDetectionThresholdMask = 0x7Fu << 20;

constexpr uint32_t DetectionThresholdReg(int8_t threshold_dbm) {
    return (static_cast<uint32_t>(threshold_dbm + 10 + 64) << 20) & kDetectionThresholdMask;
}
static_assert(DetectionThresholdReg(-105) == 0x61u << 20, "What the chip sets for our bandwidth.");

}  // namespace LR2021OokAdsb
