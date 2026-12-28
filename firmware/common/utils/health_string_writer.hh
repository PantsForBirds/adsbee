#pragma once
// What the health strings (AT+HS?) of all products share: 6 bits per character, counts in log steps, a check character.
//
// Rules for changes: a field never moves or changes its meaning. New fields go before the check character, and the
// format character goes up by one, so an older decoder says "newer format". The ADSBee 1421 counts formats in digits
// from 1, the ADSBee 1090 in capital letters from A. Change the decoders (firmware/scripts/health_string/) with it.
#include <cstdint>

namespace HealthString {

static constexpr const char* kDigits = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz-_";
static constexpr int16_t kNoLevel = INT16_MIN;

constexpr uint32_t Clamp(uint32_t value, uint32_t max) { return value < max ? value : max; }

// Number to step code: exact up to 2^kBits - 1, then 2^(kBits - 1) steps per doubling. Saturates at max_code.
template <uint8_t kBits>
constexpr uint32_t StepCode(uint32_t value, uint32_t max_code) {
    uint32_t shift = 0;
    while (value >> shift >= 1u << kBits) shift++;
    return Clamp((shift << (kBits - 1)) + (value >> shift), max_code);
}
constexpr uint32_t Steps(uint32_t value) { return StepCode<3>(value, 63); }  // Up to 25% per step.

// 2 dB steps from -120 dBm; 63: no level.
constexpr uint32_t Level(int16_t dbm) {
    if (dbm == kNoLevel) return 63;
    return dbm <= -120 ? 0 : Clamp(static_cast<uint32_t>(dbm + 121) / 2, 62);
}

// 3 degree steps from -63 C.
constexpr uint32_t Temperature(int16_t celsius) {
    return celsius <= -63 ? 0 : Clamp(static_cast<uint32_t>(celsius + 64) / 3, 63);
}

// Events per 10 s. Rounded up, so that a single event isn't lost.
inline uint32_t Per10s(uint32_t count, uint32_t duration_ms) {
    if (duration_ms == 0) return count;
    return static_cast<uint32_t>((static_cast<uint64_t>(count) * 10000 + duration_ms - 1) / duration_ms);
}

class Writer {
   public:
    // format: '0' to '9' or 'A' to 'Z'.
    Writer(char* out, char format) : out_(out) {
        Put(static_cast<uint32_t>(format <= '9' ? format - '0' : format - 'A' + 10));
    }
    __attribute__((noinline)) void Put(uint32_t digit) {  // Saves 6 kB of flash.
        *out_++ = kDigits[digit & 63];
        // CRC-6 (x^6 + x + 1) over the 6-bit digits.
        crc_ ^= digit & 63;
        for (uint8_t i = 0; i < 6; i++) {
            crc_ = static_cast<uint8_t>((crc_ & 0x20) ? ((crc_ << 1) ^ 0x03) & 0x3F : crc_ << 1);
        }
    }
    void PutVersion(uint8_t major, uint8_t minor, uint8_t patch, uint8_t rc) {
        const uint32_t version = Clamp(major, 7) << 15 | Clamp(minor, 31) << 10 | Clamp(patch, 31) << 5 | Clamp(rc, 31);
        Put(version >> 12);
        Put(version >> 6);
        Put(version);
    }
    void PutUptime(uint32_t seconds) {  // 0.8% steps.
        const uint32_t code = StepCode<8>(seconds, 4095);
        Put(code >> 6);
        Put(code);
    }
    // Writes the check character and a null terminator.
    void Finish() {
        *out_++ = kDigits[crc_];
        *out_ = '\0';
    }

   private:
    char* out_;
    uint8_t crc_ = 0x3F;
};

}  // namespace HealthString
