#pragma once
// AT+HS?: receiver health in 27 characters, for downlinks that cost per byte. Decoders:
// firmware/scripts/health_string/health_string.py and the ADSBee 1421 Web Console.
//
// Rules for changes: a field never moves or changes its meaning. New fields go before the check character and the
// format character goes up by one, so an older decoder says "newer format". Another product takes its own format
// character. Update both decoders and vectors.txt (host_test/test_health_string.cc) in the same change.
#include <cstdint>

struct HealthReport {
    static constexpr char kFormat = '1';
    static constexpr uint16_t kNumChars = 27;
    static constexpr int16_t kNoLevel = INT16_MIN;
    static constexpr uint8_t kNoShare = 255;

    enum Receiver : uint8_t { kOff = 0, kReleased, kFault, kModeS, kDF17 };  // kReleased: AT+LR_ENABLE=0 or SYNC.
    enum GNSS : uint8_t { kGNSSOff = 0, kGNSSNoData, kGNSSNoFix, kGNSSFix };
    enum Flags : uint8_t {
        kFlagFramesLost = 1 << 0,       // Since the start.
        kFlagListFull = 1 << 1,         // Since the start.
        kFlagOutputDropped = 1 << 2,    // Since the start.
        kFlagRadioRestarted = 1 << 3,   // In the window.
        kFlagSubGRestarted = 1 << 4,    // Since the start.
    };
    static constexpr uint8_t kSubGOff = 0;  // Else 1 + SettingsManager::SubGHzRadioMode.

    uint8_t version_major = 0, version_minor = 0, version_patch = 0, version_rc = 0;  // rc 0: a release.
    Receiver receiver = kOff;
    uint8_t rx_boost = 0;
    uint8_t gain = 0;  // 0 = AUTO.
    GNSS gnss = kGNSSOff;
    uint8_t reset_cause = 0;  // SysCtrlResetSourceGet(), 0 to 7.
    uint8_t subg_mode = kSubGOff;
    uint32_t uptime_s = 0;
    // Counts per 10 s over the window (HealthMonitor).
    uint32_t packets = 0;           // 1090 MHz packets from the LR2021, valid or not.
    uint8_t valid_percent = kNoShare;
    uint32_t extended_squitters = 0;  // Valid DF17 and DF18.
    int16_t strongest_dbm = kNoLevel, average_dbm = kNoLevel;  // Valid 1090 MHz packets.
    int16_t noise_dbm = kNoLevel;
    uint32_t frames_lost = 0;
    uint32_t radio_restarts = 0;  // Since the start.
    uint8_t flags = 0;
    uint16_t aircraft = 0;
    bool list_full = false;
    uint16_t aircraft_with_position = 0;
    uint32_t output_dropped = 0;  // Per 10 s.
    uint32_t subg_packets = 0;    // Valid, per 10 s.
    uint32_t max_loop_us = 0;     // In the window.
    int16_t temperature_c = 0, receiver_start_temperature_c = 0;
    uint16_t min_supply_mv = 0;  // In the window.

    // Writes kNumChars characters and a null terminator.
    void Encode(char* out) const {
        Writer w{out};
        *w.out++ = kFormat;
        w.crc = CRC6(kCRCInit, Digit(kFormat));
        w.Put(Clamp(version_major, 7) << 3 | Clamp(version_minor, 31) >> 2);
        w.Put((Clamp(version_minor, 31) & 3) << 4 | Clamp(version_patch, 31) >> 1);
        w.Put((Clamp(version_patch, 31) & 1) << 5 | Clamp(version_rc, 31));
        w.Put(receiver << 3 | Clamp(rx_boost, 7));
        w.Put(Clamp(gain, 15) << 2 | gnss);
        w.Put(Clamp(reset_cause, 7) << 3 | Clamp(subg_mode, 7));
        const uint32_t uptime = StepCode<8>(uptime_s, 4095);
        w.Put(uptime >> 6);
        w.Put(uptime & 63);
        w.Put(Steps(packets));
        w.Put(valid_percent == kNoShare ? 63 : (Clamp(valid_percent, 100) * 62u + 50) / 100);
        w.Put(Steps(extended_squitters));
        w.Put(Level(strongest_dbm));
        w.Put(Level(average_dbm));
        w.Put(Level(noise_dbm));
        w.Put(Steps(frames_lost));
        w.Put(Steps(radio_restarts));
        w.Put(flags & 63);
        w.Put(list_full ? 63 : Clamp(Steps(aircraft), 62));
        w.Put(Steps(aircraft_with_position));
        w.Put(Steps(output_dropped));
        w.Put(Steps(subg_packets));
        w.Put(Steps(max_loop_us / 100));
        w.Put(Temperature(temperature_c));
        w.Put(Temperature(receiver_start_temperature_c));
        w.Put(min_supply_mv <= 1600 ? 0 : Clamp((min_supply_mv - 1600u) / 40, 63));
        *w.out++ = kDigits[w.crc];
        *w.out = '\0';
    }

    // Number to step code: exact up to 2^kBits - 1, then 2^(kBits - 1) steps per doubling. Saturates at max_code.
    template <uint8_t kBits>
    static constexpr uint32_t StepCode(uint32_t value, uint32_t max_code) {
        uint32_t shift = 0;
        while (value >> shift >= 1u << kBits) shift++;
        const uint32_t code = (shift << (kBits - 1)) + (value >> shift);
        return code < max_code ? code : max_code;
    }
    static constexpr uint32_t Steps(uint32_t value) { return StepCode<3>(value, 63); }  // Up to 25% per step.

   private:
    static constexpr const char* kDigits = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz-_";
    static constexpr uint8_t kCRCInit = 0x3F;

    static constexpr uint32_t Clamp(uint32_t value, uint32_t max) { return value < max ? value : max; }
    static constexpr uint8_t Digit(char c) { return static_cast<uint8_t>(c - '0'); }  // Formats 0 to 9.
    // 2 dB steps from -120 dBm; 63: no level.
    static constexpr uint32_t Level(int16_t dbm) {
        if (dbm == kNoLevel) return 63;
        return dbm <= -120 ? 0 : Clamp(static_cast<uint32_t>(dbm + 121) / 2, 62);
    }
    // 3 degree steps from -63 C.
    static constexpr uint32_t Temperature(int16_t celsius) {
        return celsius <= -63 ? 0 : Clamp(static_cast<uint32_t>(celsius + 64) / 3, 63);
    }
    // CRC-6 (x^6 + x + 1) over the 6-bit digits.
    static constexpr uint8_t CRC6(uint8_t crc, uint8_t digit) {
        crc ^= digit;
        for (uint8_t i = 0; i < 6; i++) crc = static_cast<uint8_t>((crc & 0x20) ? ((crc << 1) ^ 0x03) & 0x3F : crc << 1);
        return crc;
    }
    struct Writer {
        char* out;
        uint8_t crc = kCRCInit;
        void Put(uint32_t digit) {
            *out++ = kDigits[digit];
            crc = CRC6(crc, static_cast<uint8_t>(digit));
        }
    };
};

// Rates over the last 30 to 60 s: a finished 30 s block and the one being filled. Reading changes nothing, and neither
// does AT+RX_STATS=RESET.
class HealthMonitor {
   public:
    static constexpr uint32_t kBlockMs = 30000;
    static constexpr uint32_t kMaxGapMs = 5000;  // Longer without an update (SYNC sleep): start over.

    // Running totals, which may be reset at any time.
    enum Counter : uint8_t { kFramesLost = 0, kRadioRestarts, kOutputDropped, kSubGRestarts, kNumCounters };

    // Call about once per second. The other counts are those since the last call. A new receiver_config starts over.
    void Update(uint32_t now_ms, uint32_t receiver_config, const uint32_t (&totals)[kNumCounters],
                uint32_t packets, uint32_t valid_packets, uint32_t subg_packets, bool list_full, uint16_t supply_mv) {
        if (now_ms - last_update_ms_ > kMaxGapMs || receiver_config != receiver_config_) {
            receiver_config_ = receiver_config;
            current_ = previous_ = Block();
            block_start_ms_ = last_update_ms_ = now_ms;
            packets = valid_packets = subg_packets = 0;  // From before.
        }
        if (now_ms - block_start_ms_ >= kBlockMs) {
            previous_ = current_;
            current_ = Block();
            block_start_ms_ = last_update_ms_;
        }
        current_.duration_ms = now_ms - block_start_ms_;
        last_update_ms_ = now_ms;
        for (uint8_t i = 0; i < kNumCounters; i++) {
            const uint32_t added = totals[i] >= last_totals_[i] ? totals[i] - last_totals_[i] : totals[i];
            last_totals_[i] = totals[i];
            current_.added[i] += added;
            since_start_[i] += added;
        }
        current_.packets += packets;
        current_.valid_packets += valid_packets;
        current_.subg_packets += subg_packets;
        if (list_full) current_.list_full = list_was_full_ = true;
        if (supply_mv < current_.min_supply_mv) current_.min_supply_mv = supply_mv;
    }

    void AddValidPacket(uint8_t downlink_format, int16_t dbm) {
        if (downlink_format == 17 || downlink_format == 18) current_.extended_squitters++;
        if (dbm == INT16_MIN) return;
        current_.level_sum += dbm;
        current_.num_levels++;
        if (dbm > current_.strongest_dbm) current_.strongest_dbm = dbm;
    }

    void AddLoop(uint32_t loop_us) {
        if (loop_us > current_.max_loop_us) current_.max_loop_us = loop_us;
    }

    // Fills the fields measured here.
    void Fill(HealthReport& report) const {
        const Block &a = previous_, &b = current_;
        const uint32_t duration_ms = a.duration_ms + b.duration_ms;
        const uint32_t packets = a.packets + b.packets;
        report.packets = Per10s(packets, duration_ms);
        const uint32_t valid = a.valid_packets + b.valid_packets;
        report.valid_percent =
            packets == 0 ? HealthReport::kNoShare : static_cast<uint8_t>(valid >= packets ? 100 : valid * 100 / packets);
        report.extended_squitters = Per10s(a.extended_squitters + b.extended_squitters, duration_ms);
        const uint32_t num_levels = a.num_levels + b.num_levels;
        report.strongest_dbm = a.strongest_dbm > b.strongest_dbm ? a.strongest_dbm : b.strongest_dbm;
        report.average_dbm = num_levels == 0 ? HealthReport::kNoLevel
                                             : static_cast<int16_t>((a.level_sum + b.level_sum) /
                                                                    static_cast<int32_t>(num_levels));
        report.frames_lost = Per10s(a.added[kFramesLost] + b.added[kFramesLost], duration_ms);
        report.radio_restarts = since_start_[kRadioRestarts];
        report.output_dropped = Per10s(a.added[kOutputDropped] + b.added[kOutputDropped], duration_ms);
        report.subg_packets = Per10s(a.subg_packets + b.subg_packets, duration_ms);
        report.max_loop_us = a.max_loop_us > b.max_loop_us ? a.max_loop_us : b.max_loop_us;
        report.min_supply_mv = a.min_supply_mv < b.min_supply_mv ? a.min_supply_mv : b.min_supply_mv;
        report.list_full = a.list_full || b.list_full;
        report.flags = static_cast<uint8_t>(
            (since_start_[kFramesLost] ? HealthReport::kFlagFramesLost : 0) |
            (list_was_full_ ? HealthReport::kFlagListFull : 0) |
            (since_start_[kOutputDropped] ? HealthReport::kFlagOutputDropped : 0) |
            (a.added[kRadioRestarts] + b.added[kRadioRestarts] ? HealthReport::kFlagRadioRestarted : 0) |
            (since_start_[kSubGRestarts] ? HealthReport::kFlagSubGRestarted : 0));
    }

   private:
    struct Block {
        uint32_t duration_ms = 0;
        uint32_t added[kNumCounters] = {0};
        uint32_t packets = 0, valid_packets = 0, extended_squitters = 0, subg_packets = 0;
        int32_t level_sum = 0;
        uint32_t num_levels = 0;
        uint32_t max_loop_us = 0;
        int16_t strongest_dbm = INT16_MIN;
        uint16_t min_supply_mv = UINT16_MAX;
        bool list_full = false;
    };

    // Rounded up, so that a single event isn't lost.
    static uint32_t Per10s(uint32_t count, uint32_t duration_ms) {
        if (duration_ms == 0) return count;
        return static_cast<uint32_t>((static_cast<uint64_t>(count) * 10000 + duration_ms - 1) / duration_ms);
    }

    Block previous_, current_;
    uint32_t block_start_ms_ = 0, last_update_ms_ = 0;
    uint32_t receiver_config_ = 0;
    uint32_t last_totals_[kNumCounters] = {0};
    uint32_t since_start_[kNumCounters] = {0};
    bool list_was_full_ = false;
};
