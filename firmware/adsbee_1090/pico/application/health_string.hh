#pragma once
// AT+HS?: the ADSBee's health in 41 characters. Decoders: firmware/scripts/health_string/health_string.py and the
// ADSBee 1090 Web Console. Rules for changes: common/utils/health_string_writer.hh. No receiver ID, position, network
// name or address may go in: owners paste these strings in public. host_test/test_health_string.cc writes
// vectors_1090.txt.
#include <cstdint>

#include "object_dictionary.hh"
#include "utils/health_string_writer.hh"

struct HealthReport {
    static constexpr char kFormat = 'A';
    static constexpr uint16_t kNumChars = 41;
    static constexpr uint8_t kNoShare = 255;
    static constexpr uint8_t kNumFeeds = 10;

    enum Board : uint8_t { kBoardUnknown = 0, k1090, k1090U, kPoEFeeder, km1090, km1090Eval, kGS3MPoE, kWinglet };
    enum StartCause : uint8_t {
        kStartUnknown = 0, kStartPowerOn, kStartResetPin, kStartReboot, kStartWatchdog, kStartFault, kStartCore1Stalled
    };
    enum Coprocessor : uint8_t {
        kNotFitted = 0, kOff, kFailed, kNeverAnswered, kSilent, kAnswering
    };
    enum ESP32Reset : uint8_t {
        kESP32ResetUnknown = 0, kESP32ResetPowerOn, kESP32ResetSoftware, kESP32ResetCrash, kESP32ResetWatchdog,
        kESP32ResetBrownout, kESP32ResetOther
    };
    enum Link : uint8_t { kLinkOff = 0, kLinkDown, kLinkNoAddress, kLinkUp };
    enum Feed : uint8_t { kFeedOff = 0, kFeedDown, kFeedIdle, kFeedSending, kFeedDropping };  // Fits 5 values.
    enum GNSS : uint8_t { kGNSSOff = 0, kGNSSNoData, kGNSSNoFix, kGNSSFix };
    enum Service : uint8_t { kServiceOff = 0, kServiceRunning, kServicePausedLowHeap, kServiceNotRunning };
    enum BoardFlags : uint8_t { kBoardFlagPSRAM = 1 << 0, kBoardFlagPSRAMMissing = 1 << 1, kBoardFlagBiasTee = 1 << 2 };
    enum TimeFlags : uint8_t {
        kTimeFlagPosition = 1 << 0,  // The receiver position is known.
        kTimeFlagESP32 = 1 << 1,     // Remote ID timestamps are on the MLAT clock.
        kTimeFlagSubG = 1 << 2,      // Sub-GHz timestamps are on the MLAT clock.
        kTimeFlagPPS = 1 << 3,       // GNSS time pulses are in step with the MLAT clock.
    };
    enum Flags : uint8_t {
        kFlagPacketsLost = 1 << 0,     // Since the start.
        kFlagListFull = 1 << 1,        // Since the start.
        kFlagOutputDropped = 1 << 2,   // Since the start, on a UART.
        kFlagFeedsDropped = 1 << 3,    // Since the start.
        kFlagSubGRestarted = 1 << 4,   // In the window.
        kFlagFaulted = 1 << 5,         // The RP2040 crashed since power-on.
    };

    uint8_t version_major = 0, version_minor = 0, version_patch = 0, version_rc = 0;  // rc 0: a release.
    Board board = kBoardUnknown;
    char revision = 0;  // 'A' to 'Z', else unknown.
    uint8_t board_flags = 0;
    StartCause start_cause = kStartUnknown;
    bool receiver_on = false;
    bool learning_trigger = false;
    uint32_t uptime_s = 0;
    // Counts per 10 s over the window (HealthMonitor).
    uint32_t valid_packets = 0;        // 1090 MHz.
    uint8_t valid_percent = kNoShare;  // Of the packets demodulated.
    uint32_t extended_squitters = 0;   // Valid DF17 and DF18.
    int16_t strongest_dbm = HealthString::kNoLevel, average_dbm = HealthString::kNoLevel;  // Valid packets.
    int16_t noise_dbm = HealthString::kNoLevel;
    uint16_t trigger_offset_mv = 0;
    uint16_t comparator_permille = 0;  // Time the comparator is high between packets.
    uint32_t packet_losses = 0;        // Main loop passes that found a full packet queue.
    uint8_t core_0_percent = 0, core_1_percent = 0;
    Coprocessor esp32 = kNotFitted;
    ESP32Reset esp32_reset = kESP32ResetUnknown;
    uint32_t esp32_restarts = 0;  // Since the start.
    uint32_t esp32_s = 0;         // Answering: since its start. Else: since its last answer.
    uint16_t esp32_heap_kb = 0;   // Lowest in the window, or the last known.
    Link wifi = kLinkOff, ethernet = kLinkOff;
    bool wifi_ap = false;
    bool network_time = false;
    int16_t wifi_dbm = HealthString::kNoLevel;
    Feed feeds[kNumFeeds] = {};  // By feed index. Dropping: some of its messages, in the window.
    uint32_t feed_messages_dropped = 0;  // Per 10 s.
    Service remote_id_rx = kServiceOff, remote_id_tx = kServiceOff, bluetooth = kServiceOff;
    Coprocessor subg = kNotFitted;
    uint8_t subg_mode = 0;       // SettingsManager::SubGHzRadioMode.
    uint32_t subg_restarts = 0;  // Since the start.
    uint32_t subg_packets = 0;   // Valid, per 10 s.
    GNSS gnss = kGNSSOff;
    uint8_t time_flags = 0;
    uint16_t aircraft = 0;
    bool list_full = false;
    uint16_t aircraft_with_position = 0;
    uint8_t flags = 0;
    int16_t temperature_c = 0;

    // Writes kNumChars characters and a null terminator.
    void Encode(char* out) const {
        using namespace HealthString;
        Writer w(out, kFormat);
        w.PutVersion(version_major, version_minor, version_patch, version_rc);
        const uint32_t rev = revision >= 'A' && revision <= 'Z' ? revision - 'A' + 1 : 0;
        w.Put((board & 15) << 2 | rev >> 3);
        w.Put((rev & 7) << 3 | (board_flags & 7));
        w.Put(start_cause << 3 | receiver_on << 2 | learning_trigger << 1);
        w.PutUptime(uptime_s);
        w.Put(Steps(valid_packets));
        w.Put(valid_percent == kNoShare ? 63 : (Clamp(valid_percent, 100) * 62u + 50) / 100);
        w.Put(Steps(extended_squitters));
        w.Put(Level(strongest_dbm));
        w.Put(Level(average_dbm));
        w.Put(Level(noise_dbm));
        w.Put(Clamp((trigger_offset_mv + 12u) / 25, 63));
        w.Put(Steps(comparator_permille));
        w.Put(Steps(packet_losses));
        w.Put(Clamp(core_0_percent, 100) / 2);
        w.Put(Clamp(core_1_percent, 100) / 2);
        w.Put(esp32 << 3 | esp32_reset);
        w.Put(Steps(esp32_restarts));
        w.Put(Steps(esp32_s));
        w.Put(Steps(esp32_heap_kb));
        w.Put(wifi << 4 | ethernet << 2 | wifi_ap << 1 | network_time);
        w.Put(Level(wifi_dbm));
        // 5^10 < 2^24: ten feeds in four characters, feed 0 in the lowest digit.
        uint32_t code = 0;
        for (uint8_t i = kNumFeeds; i-- > 0;) code = code * 5 + feeds[i];
        for (int8_t shift = 18; shift >= 0; shift -= 6) w.Put(code >> shift);
        w.Put(Steps(feed_messages_dropped));
        w.Put(remote_id_rx << 4 | remote_id_tx << 2 | bluetooth);
        w.Put(subg << 3 | Clamp(subg_mode, 7));
        w.Put(Steps(subg_restarts));
        w.Put(Steps(subg_packets));
        w.Put(gnss << 4 | (time_flags & 15));
        w.Put(list_full ? 63 : Clamp(Steps(aircraft), 62));
        w.Put(Steps(aircraft_with_position));
        w.Put(flags & 63);
        w.Put(Temperature(temperature_c));
        w.Finish();
    }
};

// Counts the restarts of a coprocessor from the uptime in its regular status.
class CoprocessorWatch {
   public:
    void AddStatus(uint32_t now_ms, uint32_t uptime_ms) {
        const bool wrapped = last_uptime_ms_ > UINT32_MAX - kWrapMs && uptime_ms < kWrapMs;
        if (answered_ && uptime_ms < last_uptime_ms_ && !wrapped) restarts_++;
        answered_ = answered_since_power_cycle_ = true;
        last_uptime_ms_ = uptime_ms;
        last_answer_ms_ = now_ms;
    }
    // The RP2040 cut its power. A power cycle after which it never answered is a restart of its own.
    void AddPowerCycle() {
        if (!answered_since_power_cycle_) restarts_++;
        answered_since_power_cycle_ = false;
    }
    HealthReport::Coprocessor State(uint32_t now_ms, uint32_t timeout_ms) const {
        if (!answered_) return HealthReport::kNeverAnswered;
        return now_ms - last_answer_ms_ > timeout_ms ? HealthReport::kSilent : HealthReport::kAnswering;
    }
    uint32_t restarts() const { return restarts_; }
    // Answering: since its start. Else since its last answer, or since the RP2040's start.
    uint32_t Seconds(uint32_t now_ms, uint32_t timeout_ms) const {
        const bool answering = State(now_ms, timeout_ms) == HealthReport::kAnswering;
        return (answering ? last_uptime_ms_ : now_ms - last_answer_ms_) / 1000;
    }

   private:
    static constexpr uint32_t kWrapMs = 600'000;
    uint32_t last_uptime_ms_ = 0, last_answer_ms_ = 0;
    uint32_t restarts_ = 0;
    bool answered_ = false, answered_since_power_cycle_ = true;
};

// Rates over the last 30 to 60 s: a finished 30 s block and the one being filled. Reading changes nothing.
class HealthMonitor {
   public:
    static constexpr uint32_t kBlockMs = 30'000;
    static constexpr uint32_t kESP32SilentMs = 2'000;
    static constexpr uint32_t kSubGSilentMs = 2'000;

    struct Second {
        uint32_t packets = 0, valid_packets = 0;  // 1090 MHz.
        uint32_t subg_packets = 0;                // Valid.
        uint8_t core_0_percent = 0, core_1_percent = 0;
        bool list_full = false;
        uint32_t output_dropped = 0;  // Running total.
    };
    // Call about once per second, with the counts since the last call.
    void Update(uint32_t now_ms, const Second& second);

    void AddValidPacket(uint8_t downlink_format, int16_t dbm) {
        if (downlink_format == 17 || downlink_format == 18) current_.extended_squitters++;
        if (dbm == INT16_MIN) return;
        current_.level_sum += dbm;
        current_.num_levels++;
        if (dbm > current_.strongest_dbm) current_.strongest_dbm = dbm;
    }
    void AddPacketLoss() {
        current_.packet_losses++;
        flags_ |= HealthReport::kFlagPacketsLost;
    }
    void AddESP32Status(uint32_t now_ms, const ObjectDictionary::ESP32DeviceStatus& status);
    void AddESP32PowerCycle() { esp32_.AddPowerCycle(); }
    void AddSubGStatus(uint32_t now_ms, uint32_t uptime_ms);

    // Fills the fields measured here. The caller turns off the feeds and links that are off, and sets esp32 and subg to
    // kNotFitted, kOff or kFailed if they are.
    void Fill(uint32_t now_ms, HealthReport& report) const;

   private:
    struct Block {
        uint32_t duration_ms = 0;
        uint32_t packets = 0, valid_packets = 0, extended_squitters = 0, subg_packets = 0;
        uint32_t packet_losses = 0, feed_messages_dropped = 0;
        int32_t level_sum = 0;
        uint32_t num_levels = 0;
        int16_t strongest_dbm = INT16_MIN;
        uint16_t core_0_percent_sum = 0, core_1_percent_sum = 0, num_seconds = 0;
        uint16_t esp32_heap_kb = UINT16_MAX;
        uint16_t feeds_sending = 0, feeds_dropping = 0;
        bool list_full = false, subg_restarted = false;
    };

    Block previous_, current_;
    uint32_t block_start_ms_ = 0;
    CoprocessorWatch esp32_, subg_;
    uint32_t feed_messages_dropped_ = 0;  // The ESP32's running total.
    uint8_t esp32_reset_reason_ = 0, network_flags_ = 0;
    uint16_t feeds_connected_ = 0;
    uint16_t esp32_heap_kb_ = 0;  // The latest.
    int8_t wifi_rssi_dbm_ = 0;
    uint8_t flags_ = 0;
};

extern HealthMonitor health_monitor;

void InitHealth();  // First thing in main(): the watchdog's setup overwrites the cause of the start.
void UpdateHealth(uint32_t now_ms);  // After each aircraft dictionary update.
HealthReport GetHealthReport();      // Asks no coprocessor.
