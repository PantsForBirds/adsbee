#pragma once

#include <cstdint>
#include <cstdio>

// 128-bit UUIDs (RFC 9562), stored as 16 bytes, MSB first.
namespace UUID {

static constexpr uint16_t kNumBytes = 16;
static constexpr uint16_t kStrLen = 36;  // xxxxxxxx-xxxx-xxxx-xxxx-xxxxxxxxxxxx
static constexpr uint16_t kNumRandomBytes = 10;
static constexpr uint16_t kReceiverIDNumBytes = 8;  // A receiver ID (readsb's 0xe3 frame); see FromReceiverID().
static constexpr uint64_t kMsPerDay = 86400000;

/**
 * Writes the lower case canonical form (what readsb and `cat /proc/sys/kernel/random/uuid` print).
 * @param[out] buf At least kStrLen + 1 chars.
 */
inline void ToStr(const uint8_t id[kNumBytes], char *buf) {
    snprintf(buf, kStrLen + 1, "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x", id[0], id[1],
             id[2], id[3], id[4], id[5], id[6], id[7], id[8], id[9], id[10], id[11], id[12], id[13], id[14], id[15]);
}

/**
 * Version 7 UUID: 48-bit Unix timestamp in ms, version 7, 12 random bits, variant 0b10, 62 random bits.
 * @param[in] random kNumRandomBytes random bytes (the version and variant bits overwrite 6 of their bits).
 */
inline void MakeV7(uint64_t unix_ms, const uint8_t random[kNumRandomBytes], uint8_t out[kNumBytes]) {
    for (uint16_t i = 0; i < 6; i++) out[i] = (unix_ms >> (8 * (5 - i))) & 0xFF;
    for (uint16_t i = 0; i < kNumRandomBytes; i++) out[6 + i] = random[i];
    out[6] = 0x70 | (out[6] & 0x0F);
    out[8] = 0x80 | (out[8] & 0x3F);
}

/**
 * The UUID for an 8-byte receiver ID: the receiver ID twice. Migration uses it so a feed keeps its identity.
 */
inline void FromReceiverID(const uint8_t receiver_id[kReceiverIDNumBytes], uint8_t out[kNumBytes]) {
    for (uint16_t i = 0; i < kNumBytes; i++) out[i] = receiver_id[i % kReceiverIDNumBytes];
}

// Days since 1970-01-01 of a proleptic Gregorian date (month 1-12).
constexpr int64_t DaysFromCivil(int64_t year, uint32_t month, uint32_t day) {
    year -= month <= 2;
    const int64_t era = (year >= 0 ? year : year - 399) / 400;
    const uint32_t yoe = static_cast<uint32_t>(year - era * 400);
    const uint32_t doy = (153 * (month > 2 ? month - 3 : month + 9) + 2) / 5 + day - 1;
    const uint32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + static_cast<int64_t>(doe) - 719468;
}

}  // namespace UUID
