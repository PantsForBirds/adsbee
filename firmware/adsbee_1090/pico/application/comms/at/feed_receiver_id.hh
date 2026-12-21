#pragma once

#include <cstdint>
#include <string_view>

#include "uuid.hh"

// Value of AT+FEED_RECEIVER_ID, case-insensitive: a UUID (32 hex digits, dashes ignored), a receiver ID (16 hex digits,
// sent as the UUID of the receiver ID twice), NEW or DEFAULT.
namespace FeedReceiverID {

static constexpr uint16_t kNumBytes = UUID::kNumBytes;

enum Parsed { kInvalid, kUUID, kNew, kDefault };

inline int HexDigit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

inline bool IsWord(std::string_view arg, std::string_view word) {
    if (arg.length() != word.length()) return false;
    for (uint16_t i = 0; i < word.length(); i++) {
        char c = arg[i];
        if (c >= 'a' && c <= 'z') c -= 'a' - 'A';
        if (c != word[i]) return false;
    }
    return true;
}

// Writes the UUID to out for kUUID; leaves out unchanged otherwise.
inline Parsed Parse(std::string_view arg, uint8_t out[kNumBytes]) {
    if (IsWord(arg, "NEW")) return kNew;
    if (IsWord(arg, "DEFAULT")) return kDefault;
    uint8_t bytes[kNumBytes];
    uint16_t num_digits = 0;
    for (char c : arg) {
        if (c == '-') continue;
        int digit = HexDigit(c);
        if (digit < 0 || num_digits >= 2 * kNumBytes) return kInvalid;
        bytes[num_digits / 2] = num_digits % 2 ? (bytes[num_digits / 2] | digit) : static_cast<uint8_t>(digit << 4);
        num_digits++;
    }
    if (num_digits == 2 * UUID::kReceiverIDNumBytes) {
        UUID::FromReceiverID(bytes, out);
        return kUUID;
    }
    if (num_digits != 2 * kNumBytes) return kInvalid;
    for (uint16_t i = 0; i < kNumBytes; i++) out[i] = bytes[i];
    return kUUID;
}

}  // namespace FeedReceiverID
