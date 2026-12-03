#include "nmea_parser.hh"

#include <cstdlib>  // For strtol, strtof, atoi.
#include <cstring>  // For strlen, strncmp.

#include "geo_utils.hh"

namespace {

// Convert a single hex character to its nibble value, or -1 if not a hex digit.
int8_t HexCharToNibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

// Parse an NMEA latitude/longitude field in ddmm.mmmm / dddmm.mmmm format plus a hemisphere
// character ('N'/'S'/'E'/'W') into AWB. Returns false if either field is empty or not a coordinate.
enum class Axis { latitude, longitude };

bool ParseLatLon(const char* coord, const char* hemi, Axis axis, uint32_t& out_awb) {
    const bool latitude = axis == Axis::latitude;
    const char positive = latitude ? 'N' : 'E';
    const char negative = latitude ? 'S' : 'W';
    if ((*hemi != positive && *hemi != negative) || hemi[1]) return false;

    const unsigned limit = latitude ? 90 : 180;
    unsigned degrees = 0;
    for (unsigned i = 0; i < (latitude ? 2u : 3u); ++i) {
        if (*coord < '0' || *coord > '9') return false;
        degrees = degrees * 10 + (*coord++ - '0');
    }
    const char* minutes = coord;
    if (coord[0] < '0' || coord[0] > '5' || coord[1] < '0' || coord[1] > '9') return false;
    const unsigned whole_minutes = degrees * 60 + (coord[0] - '0') * 10 + (coord[1] - '0');
    coord += 2;
    if (*coord && (*coord != '.' || !coord[1])) return false;
    if (degrees > limit || (degrees == limit && strspn(minutes, "0.") != strlen(minutes))) return false;

    constexpr int kMinuteDecimals = 7;
    int64_t fraction = 0;
    int num_fraction_digits = 0;
    bool round_up = false;
    if (*coord) {
        for (const char* p = coord + 1; *p != '\0'; p++) {
            if (*p < '0' || *p > '9') return false;
            if (num_fraction_digits < kMinuteDecimals) {
                fraction = fraction * 10 + (*p - '0');
                num_fraction_digits++;
            } else if (num_fraction_digits == kMinuteDecimals) {
                round_up = *p >= '5';
                num_fraction_digits++;
            }
        }
    }
    for (int i = num_fraction_digits; i < kMinuteDecimals; i++) fraction *= 10;
    const int64_t minutes_e7 = static_cast<int64_t>(whole_minutes) * 10000000 + fraction + (round_up ? 1 : 0);

    constexpr uint64_t kMinutesE7PerTurn = 360ull * 60 * 10000000;
    out_awb = ScaledToAWB(*hemi == negative ? -minutes_e7 : minutes_e7, kMinutesE7PerTurn);
    return true;
}

constexpr float kMetersToFeet = 3.28084f;

// Parse a decimal field (e.g. "-32.57") into hundredths, rounded half away from zero, without floating point.
// Returns false if the field is empty or not a number.
bool ParseHundredths(const char* field, int32_t& out_hundredths) {
    if (field == nullptr || field[0] == '\0') return false;
    bool negative = field[0] == '-';
    const char* p = (field[0] == '-' || field[0] == '+') ? field + 1 : field;
    int32_t value = 0;
    bool has_digit = false;
    for (; *p >= '0' && *p <= '9'; p++) {
        if (value > INT32_MAX / 1000) return false;  // Leaves room for the fraction digits below.
        value = value * 10 + (*p - '0');
        has_digit = true;
    }
    int32_t fraction = 0;  // Thousandths, for rounding.
    if (*p == '.') {
        p++;
        for (int32_t scale = 100; *p >= '0' && *p <= '9'; p++, scale /= 10) {
            fraction += (*p - '0') * scale;
            has_digit = true;
        }
    }
    if (!has_digit || *p != '\0') return false;
    value = value * 100 + (fraction + 5) / 10;
    out_hundredths = negative ? -value : value;
    return true;
}

struct UTCTimeOfDay {
    uint8_t hour, minute, second;
    uint16_t millisecond;
};

bool ParseUTCTime(const char* field, UTCTimeOfDay& time, NMEAParser::GNSSFix& fix) {
    if (field == nullptr || strlen(field) < 6) return false;
    for (uint8_t i = 0; i < 6; i++) {
        if (field[i] < '0' || field[i] > '9') return false;
    }

    uint8_t hour = static_cast<uint8_t>((field[0] - '0') * 10 + field[1] - '0');
    uint8_t minute = static_cast<uint8_t>((field[2] - '0') * 10 + field[3] - '0');
    uint8_t second = static_cast<uint8_t>((field[4] - '0') * 10 + field[5] - '0');
    if (hour > 23 || minute > 59 || second > 60) return false;

    uint16_t millisecond = 0;
    if (field[6] != '\0' && field[6] != '.') return false;
    if (field[6] == '.') {
        if (field[7] == '\0') return false;
        uint16_t scale = 100;
        for (uint16_t i = 7; field[i] != '\0'; i++, scale /= 10) {
            if (field[i] < '0' || field[i] > '9') return false;
            millisecond += static_cast<uint16_t>(field[i] - '0') * scale;
        }
    }

    time = {hour, minute, second, millisecond};
    fix.utc_time_valid = true;
    fix.utc_hour = hour;
    fix.utc_minute = minute;
    fix.utc_second = second;
    fix.utc_millisecond = millisecond;
    return true;
}

bool ParseUTCDate(const char* field, uint32_t& days_since_epoch) {
    if (strlen(field) != 6) return false;
    for (uint8_t i = 0; i < 6; i++) {
        if (field[i] < '0' || field[i] > '9') return false;
    }
    uint8_t day = (field[0] - '0') * 10 + field[1] - '0';
    uint8_t month = (field[2] - '0') * 10 + field[3] - '0';
    uint16_t year = (field[4] - '0') * 10 + field[5] - '0';
    // NMEA's two-digit year is interpreted within the GNSS era, 1980-2079.
    year += year >= 80 ? 1900 : 2000;
    auto leap_year = [](uint16_t y) { return y % 4 == 0 && (y % 100 != 0 || y % 400 == 0); };
    static constexpr uint8_t month_days[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (month < 1 || month > 12 || day < 1 ||
        day > month_days[month - 1] + (month == 2 && leap_year(year))) return false;
    days_since_epoch = 0;
    for (uint16_t y = 1970; y < year; y++) days_since_epoch += leap_year(y) ? 366 : 365;
    for (uint8_t m = 1; m < month; m++) days_since_epoch += month_days[m - 1] + (m == 2 && leap_year(year));
    days_since_epoch += day - 1;
    return true;
}


}  // namespace

bool NMEAParser::GetUTCUnixMs(uint64_t now_ms, uint64_t& utc_unix_ms) const {
    uint64_t age_ms = now_ms - utc_update_timestamp_ms_;
    if (!utc_valid_ || age_ms >= kUTCStaleTimeoutMs) return false;
    utc_unix_ms = utc_unix_ms_ + age_ms;
    return true;
}

NMEAParser::SentenceType NMEAParser::IngestByte(char c) {
    if (c == '$') {
        // Start of a new sentence; reset accumulation state.
        in_sentence_ = true;
        line_len_ = 0;
        running_checksum_ = 0;
        reading_checksum_ = false;
        checksum_char_count_ = 0;
        return kSentenceNone;
    }

    if (!in_sentence_) {
        return kSentenceNone;  // Junk before a '$'; ignore.
    }

    if (c == '\r' || c == '\n') {
        // End of sentence. Validate checksum (if one was provided) then parse.
        bool complete = in_sentence_ && line_len_ > 0;
        in_sentence_ = false;
        if (!complete) return kSentenceNone;

        if (reading_checksum_) {
            if (checksum_char_count_ != 2) return kSentenceChecksumFail;
            int8_t hi = HexCharToNibble(checksum_chars_[0]);
            int8_t lo = HexCharToNibble(checksum_chars_[1]);
            if (hi < 0 || lo < 0) return kSentenceChecksumFail;
            uint8_t expected = static_cast<uint8_t>((hi << 4) | lo);
            if (expected != running_checksum_) return kSentenceChecksumFail;
        }
        // No '*' / checksum present: accept (tolerant of receivers that omit it).
        line_buf_[line_len_] = '\0';
        return ParseLine();
    }

    if (c == '*') {
        // Remainder of the line is the two-character checksum; stop XOR accumulation.
        reading_checksum_ = true;
        return kSentenceNone;
    }

    if (reading_checksum_) {
        if (checksum_char_count_ < 2) {
            checksum_chars_[checksum_char_count_++] = c;
        }
        return kSentenceNone;
    }

    // Body character: accumulate into the line buffer and update the running checksum.
    running_checksum_ ^= static_cast<uint8_t>(c);
    if (line_len_ < kLineBufMaxLen - 1) {
        line_buf_[line_len_++] = c;
    } else {
        // Overflow: drop the sentence to avoid a buffer overrun.
        in_sentence_ = false;
        return kSentenceMalformed;
    }
    return kSentenceNone;
}

NMEAParser::SentenceType NMEAParser::ParseLine() {
    // Split line_buf_ on ',' into field pointers (in place). Field 0 is the address field
    // (talker + sentence type), e.g. "GPGGA".
    char* fields[kMaxNumFields];
    uint8_t num_fields = 0;
    fields[num_fields++] = line_buf_;
    for (uint16_t i = 0; i < line_len_ && num_fields < kMaxNumFields; i++) {
        if (line_buf_[i] == ',') {
            line_buf_[i] = '\0';
            fields[num_fields++] = &line_buf_[i + 1];
        }
    }

    const char* addr = fields[0];
    // Address field is the 2-char talker + 3-char sentence type. Match on the sentence type only
    // (last 3 chars) to be talker-agnostic.
    uint16_t addr_len = static_cast<uint16_t>(strlen(addr));
    if (addr_len < 5) return kSentenceUnknown;
    const char* type = addr + (addr_len - 3);

    if (strncmp(type, "GGA", 3) == 0) {
        return ParseGGA(fields, num_fields);
    }
    if (strncmp(type, "GSA", 3) == 0) {
        fix_.nav_mode = 0;
        if (num_fields < 3) return kSentenceMalformed;
        const char* mode = fields[2];
        if (mode[0] < '1' || mode[0] > '3' || mode[1] != '\0') return kSentenceMalformed;
        fix_.nav_mode = mode[0] - '0';
        fix_.nav_mode_timestamp_ms = timestamp_ms_;
        return kSentenceGSA;
    }
    if (strncmp(type, "RMC", 3) == 0) {
        return ParseRMC(fields, num_fields);
    }
    if (strncmp(type, "GST", 3) == 0) {
        return ParseGST(fields, num_fields);
    }
    return kSentenceUnknown;
}

// GGA field layout (talker-agnostic):
//   0: address  1: UTC time  2: lat  3: N/S  4: lon  5: E/W  6: fix quality
//   7: num satellites  8: HDOP  9: altitude (MSL)  10: altitude units (M)  11: geoid separation
//   12: geoid separation units (M)  ...
NMEAParser::SentenceType NMEAParser::ParseGGA(const char* const* fields, uint8_t num_fields) {
    fix_.altitude_valid = false;
    fix_.altitude_ft = 0;
    if (num_fields < 11) {
        fix_.valid = false;
        return kSentenceMalformed;
    }

    uint8_t fix_quality = static_cast<uint8_t>(atoi(fields[6]));
    fix_.fix_quality = fix_quality;
    fix_.num_satellites = static_cast<uint8_t>(atoi(fields[7]));
    UTCTimeOfDay time;
    ParseUTCTime(fields[1], time, fix_);
    fix_.hdop = fields[8][0] != '\0' ? strtof(fields[8], nullptr) : -1.0f;

    if (strcmp(fields[10], "M") == 0) {
        char* end;
        const float feet = strtof(fields[9], &end) * kMetersToFeet;
        if (end != fields[9] && *end == '\0' && feet >= INT32_MIN && feet < -static_cast<float>(INT32_MIN)) {
            fix_.altitude_ft = static_cast<int32_t>(feet);
            fix_.altitude_valid = true;
        }
    }
    // An empty field means the receiver does not know the geoid; older receivers end the sentence before it.
    fix_.geoid_separation_valid = num_fields > 11 && ParseHundredths(fields[11], fix_.geoid_separation_cm);

    uint32_t lat, lon;
    if (fix_quality > 0 && ParseLatLon(fields[2], fields[3], Axis::latitude, lat) && ParseLatLon(fields[4], fields[5], Axis::longitude, lon)) {
        fix_.latitude_awb = lat;
        fix_.longitude_awb = lon;
        fix_.valid = true;
        fix_.last_update_timestamp_ms = timestamp_ms_;
    } else {
        fix_.valid = false;
    }
    return kSentenceGGA;
}

// RMC field layout (talker-agnostic):
//   0: address  1: UTC time  2: status (A=valid, V=void)  3: lat  4: N/S  5: lon  6: E/W
//   7: speed over ground (knots)  8: course over ground (deg)  9: date  ... (trailing fields vary)
NMEAParser::SentenceType NMEAParser::ParseRMC(const char* const* fields, uint8_t num_fields) {
    rmc_status_active_ = false;
    rmc_leap_second_ = false;
    if (num_fields < 10) {
        fix_.valid = false;
        utc_valid_ = false;
        return kSentenceMalformed;
    }

    bool status_valid = strcmp(fields[2], "A") == 0;
    bool status_known = status_valid || strcmp(fields[2], "V") == 0;
    UTCTimeOfDay time;
    bool time_valid = ParseUTCTime(fields[1], time, fix_);
    uint32_t days_since_epoch;
    // POSIX time cannot represent a leap second. Wait for the next ordinary RMC sample.
    utc_valid_ = status_known && time_valid && time.second < 60 && ParseUTCDate(fields[9], days_since_epoch);
    rmc_leap_second_ = status_valid && time_valid && time.second == 60;
    rmc_status_active_ = status_valid;
    if (utc_valid_) {
        utc_unix_ms_ = (static_cast<uint64_t>(days_since_epoch) * 86400 + time.hour * 3600 + time.minute * 60 +
                        time.second) * 1000 + time.millisecond;
        utc_update_timestamp_ms_ = timestamp_ms_;
    }

    if (fields[7][0] != '\0') {
        fix_.speed_kts = static_cast<int32_t>(strtof(fields[7], nullptr));
    }
    if (fields[8][0] != '\0') {
        fix_.heading_deg = strtof(fields[8], nullptr);
    }

    uint32_t lat, lon;
    if (status_valid && ParseLatLon(fields[3], fields[4], Axis::latitude, lat) && ParseLatLon(fields[5], fields[6], Axis::longitude, lon)) {
        fix_.latitude_awb = lat;
        fix_.longitude_awb = lon;
        fix_.valid = true;
        fix_.last_update_timestamp_ms = timestamp_ms_;
    } else {
        fix_.valid = false;
    }
    return kSentenceRMC;
}

NMEAParser::PPSLabel NMEAParser::GetRMCPPSLabel(uint64_t& unix_seconds, uint16_t max_offset_ms) const {
    if (!utc_valid_) return PPSLabel::Invalid;
    uint16_t fraction_ms = utc_unix_ms_ % 1000;
    if (fraction_ms > max_offset_ms && 1000 - fraction_ms > max_offset_ms) return PPSLabel::BetweenPulses;
    unix_seconds = (utc_unix_ms_ + 500) / 1000;
    return rmc_status_active_ ? PPSLabel::Fix : PPSLabel::TimeOnly;
}

// GST field layout (talker-agnostic):
//   0: address  1: UTC time  2: RMS of pseudorange residuals  3: error ellipse semi-major (m)
//   4: semi-minor (m)  5: orientation (deg)  6: latitude error (m)  7: longitude error (m)
//   8: altitude error (m)  (all 1 sigma)
NMEAParser::SentenceType NMEAParser::ParseGST(const char* const* fields, uint8_t num_fields) {
    if (num_fields < 9) return kSentenceMalformed;

    // Empty while the receiver has no fix.
    fix_.altitude_std_dev_valid = ParseHundredths(fields[8], fix_.altitude_std_dev_cm);
    if (fix_.altitude_std_dev_valid) {
        fix_.altitude_std_dev_timestamp_ms = timestamp_ms_;
    }
    return kSentenceGST;
}
