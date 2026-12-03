#ifndef UI_FRAME_HH_
#define UI_FRAME_HH_

#include <cmath>
#include <cstdint>

#include "gnss_diag.hh"  // GnssDiag (plain struct, shared with the RP2040)

// UiFrame: everything the Winglet UI shows, in one plain struct, filled once per loop by the
// ScreenManager (ESP-IDF side) and by the host parity harness (from the simulator's fixtures).
// It mirrors the simulator's UiFrame (winglet-ui-sim src/adapter.js) field for field where the
// design uses a field, so the UI core (ui_model / ui_shell / screens) is pure C++ and runs on
// the host unchanged. No ESP-IDF headers here.
//
// Null convention (the simulator's `null`): doubles are NaN (kNull, IsNull()); strings are empty.

namespace winglet_ui {

constexpr double kNull = NAN;
inline bool IsNull(double v) { return std::isnan(v); }

constexpr int kUiMaxTraffic = 400;  // >= AircraftDictionary::kMaxNumAircraft (checked in screen_manager.cpp)
constexpr int kUiMaxFeeds = 4;

enum class PowerSource : uint8_t { kBattery, kUsb, kPoe };
enum class ChargeStatus : uint8_t { kNotCharging, kFast, kDone };
enum class TrafficSrc : uint8_t { kModeS, kUat };

struct UiTraffic {
    uint32_t uid = 0;           // unique per aircraft (ICAO + type), list/card identity
    char hex[8] = "";           // "A1B2C3" (lower case in the sim data; shown upper case)
    char callsign[9] = "";      // trimmed, may be empty
    char reg[9] = "";           // registration: no database on the device (empty)
    char type[5] = "";          // aircraft type: no database on the device (empty)
    char squawk[5] = "";        // "1200", empty when unknown
    TrafficSrc src = TrafficSrc::kModeS;
    double lat_deg = kNull, lon_deg = kNull;   // null = no position
    double direction_deg = kNull;              // track (or heading)
    double baro_alt_ft = kNull, gnss_alt_ft = kNull;
    double speed_kts = kNull, vrate_fpm = kNull;
    bool airborne = true;
    double age_s = 0;           // seconds since the last message
    double last_update_ms = 0;  // time of the last position update (changes = a new position report)
    // convenience values the simulator's recordings carry (relative to ownship); null on the device
    double dist_nm = kNull, brg_deg = kNull, rel_alt_ft = kNull;
};

struct UiFeed {
    char name[24] = "";
    bool connected = false;
};

struct UiFrame {
    uint32_t seq = 0;   // changes with every new frame (the model updates its memory once per frame)
    double t_unix = 0;  // UTC seconds (clock + history buckets); monotonic seconds while time_valid is false
    bool time_valid = true;  // false: no UTC yet (the clock shows "--:--"; device until GNSS time is forwarded)
    bool fixed = false; // fixed station (feeder): rx_position.source == FIXED

    struct Ownship {
        bool valid = false;
        double lat_deg = kNull, lon_deg = kNull;
        double baro_alt_ft = kNull, gnss_alt_ft = kNull;
        double track_deg = kNull, gs_kts = kNull;
        bool on_ground = false;
        double nacp = kNull, nic = kNull;
    } ownship;

    struct Gnss {
        bool fix = false;
        int num_sats = 0;
        double hdop = 99;
    } gnss;

    // GNSS receiver diagnostics (the u-blox UBX output, GnssDiag from the RP2040; the simulator's gnssDiag). valid: a
    // block arrived; age_s: seconds since. The fields keep the UBX units (gnss_diag.hh). Drawn by screens/scr_gnss_diag.cpp.
    struct GnssDiagFrame {
        bool valid = false;
        double age_s = kNull;
        GnssDiag d;
        // The GNSS settings (AT+GNSS), so the page can say why there is no block (t-0533; the simulator's gnssSetting).
        enum class Setting : uint8_t { kUblox, kOff, kOther } setting = Setting::kUblox;
    } gnss_diag;

    int num_traffic = 0;
    UiTraffic* traffic = nullptr;  // num_traffic entries (storage owned by the caller, PSRAM on the device)

    struct TrafficMetrics {
        int num_mode_s_aircraft = 0, num_uat_aircraft = 0;
        double valid_extended_squitter_frames = kNull;  // per second (1 s window); null = not forwarded
        double valid_uat_adsb_frames = kNull, valid_uat_uplink_frames = kNull;
        double aircraft_per_min = kNull;                // feeder 24 h graph sample (sim: minute aggregate)
        double position_reports_per_min_proxy = kNull;
    } traffic_metrics;

    struct Ahrs {
        bool valid = false;
        double pitch_deg = 0, roll_deg = 0, heading_deg = 0;
        double turn_rate_dps = kNull, g_load = 1;
        // Firmware only (t-0579; the simulator never shows the attitude page while not valid): why it is not valid
        // (0 none / no data, 1 turning without GNSS, 2 acceleration recovery) and the seconds until it may be again.
        int invalid_reason = 0;
        double invalid_left_s = 0;
    } ahrs;

    struct Battery {
        int soc_pct = 0;
        double time_to_empty_min = -1;  // < 0: not on battery / unknown
        double remaining_mah = kNull, avg_current_ma = kNull, avg_power_mw = kNull;
    } battery;

    struct Charger {
        bool power_good = false;
        ChargeStatus charge_status = ChargeStatus::kNotCharging;
    } charger;

    PowerSource power_source = PowerSource::kBattery;

    struct Baro {
        double pressure_hpa = kNull, temp_c = kNull;
    } baro;
    double ambient_lux = kNull;

    struct Wifi {
        bool up = false;          // access point up (or a station joined)
        bool sta_has_ip = false;  // joined a network as a station
        char ip[48] = "";
    } wifi;
    struct Ethernet {
        bool has_ip = false;
        char ip[48] = "";
    } ethernet;

    int num_feeds = 0;
    UiFeed feeds[kUiMaxFeeds];
    int efb_gdl90_clients = 0;

    struct System {
        bool sd_mounted = true;
        char fw_version[24] = "";
        char board_rev[4] = "";
        double uptime_s = kNull;
        double rx_last_msg_age_s = kNull;  // null: taken from the traffic ages
    } system;
};

}  // namespace winglet_ui

#endif  // UI_FRAME_HH_
