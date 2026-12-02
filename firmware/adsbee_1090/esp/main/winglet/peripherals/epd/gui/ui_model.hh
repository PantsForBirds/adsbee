#ifndef UI_MODEL_HH_
#define UI_MODEL_HH_

#include <cstddef>
#include <cstdint>

#include "ui_frame.hh"

// Derived state for the Winglet UI (port of the simulator's src/concepts/wl/model.js, concept #5):
// everything a screen shows that is computed from the UiFrame lives here, ONE function per fact, so the
// status column, the LEDs, the alert banner and the pages can never disagree.
//
//   Derive(frame, mem, settings, out) -> Derived   (mem = per-device memory: history, "was connected", silenced)
//
// Numbers are formatted exactly as JavaScript does (Math.round, toFixed, toLocaleString("en-US"), Math.hypot):
// the host parity harness compares every pixel with the simulator.

namespace winglet_ui {

// ---- JavaScript-compatible number helpers --------------------------------------------------------
double JsRound(double v);                                  // Math.round: floor(v + 0.5)
double JsHypot(double a, double b);                        // Math.hypot (V8: normalised Kahan sum)
double JsMod(double a, double b);                          // the % operator (fmod)
// toFixed(digits) into buf (ties away from zero, as JavaScript does on exact ties). Returns buf.
const char* JsToFixed(char* buf, size_t len, double v, int digits);
// Math.round(v).toLocaleString("en-US"): "4,547", "-1,200". Returns buf.
const char* JsLocaleInt(char* buf, size_t len, double v);

// ---- settings (model §4) ------------------------------------------------------------------------
enum SettingId : uint8_t { kSetMode, kSetAux, kSetBuzzer, kSetLight, kSetAltband, kSetRange, kSetWifi, kNumSettings };
enum class Mode : uint8_t { kCockpit, kGround, kFeeder };

struct SettingDef {
    const char* id;            // NVS key suffix and the simulator's id ("mode", "aux", ...)
    const char* label;         // "Traffic buzzer"
    const char* const* values; // stored values ("COCKPIT", "+-2000FT", "10NM")
    uint8_t num_values;
    uint8_t def;               // default index
};
extern const SettingDef kSettings[kNumSettings];

struct Settings {
    uint8_t v[kNumSettings];   // index into kSettings[i].values
    Settings();                // defaults
    const char* Value(SettingId id) const { return kSettings[id].values[v[id]]; }
    Mode mode() const { return (Mode)v[kSetMode]; }
    void Cycle(SettingId id, int dir = 1);
};
// display form of a setting's value: "COCKPIT" -> "Cockpit", "10NM" -> "10 NM", "+-2000FT" -> "+/-2,000 ft"
const char* ShowValue(char* buf, size_t len, const char* v);

constexpr int kNumRanges = 5;
extern const int kRangesNm[kNumRanges];  // 2, 5, 10, 20, 40
int RangeIndexOfSetting(const Settings& s);

// ---- formatters (one place each) -------------------------------------------------------------------
const char* Clock(char* buf, size_t len, double t_unix);        // "18:44"
const char* RelAltTag(char* buf, size_t len, double ft);        // "+05" / "-09" / "--"
const char* FmtNm(char* buf, size_t len, double d);             // "0.02" / "1.4" / "38" / "--"
const char* FmtFt(char* buf, size_t len, double ft);            // "4,547" / "--"
const char* FmtDur(char* buf, size_t len, double min);          // "13 h 24 min" / "42 min" / "--"
// Battery time left in the status column (t-0472): "42m" under an hour, "13h" from an hour (max 999h), "" unknown.
const char* ColumnTime(char* buf, size_t len, double min);
constexpr int kColumnW = 27;  // every status column word fits 27 px (sim gate tools/t0467/column_gate.mjs)
// Age of a message in one compact form, so it always fits (t-0479): "75 s" under 2 min, "42 min" under 2 h,
// "27 h" under 2 days, then "4 d"; "--" unknown.
const char* FmtAge(char* buf, size_t len, double s);
const char* FmtUptime(char* buf, size_t len, double s);         // "3 d 2 h" / "2 h 5 min" / "12 min"
int ClockPos(double brg, double trk);                           // 1..12
const char* CallsignOf(char* buf, size_t len, const UiTraffic& t);

// ---- history (graphs) ----------------------------------------------------------------------------
enum HistKey : uint8_t { kHAc, kHPos, kHA1090, kHUat, kHSats, kHBatt, kNumHistKeys };
struct HistRow {
    double b = 0, t = 0;
    double max[kNumHistKeys] = {};
    double sum[kNumHistKeys] = {};
    double n = 0;
};
class History {
   public:
    static constexpr int kMaxKeep = 60;
    History(double bucket_s, int keep) : bucket_s_(bucket_s), keep_(keep) {}
    // sample[k] for the keys in `mask` (bit k); others are not stored (as in the simulator)
    void Add(double t, const double* sample, uint8_t mask);
    int Rows() const { return n_; }
    const HistRow& Row(int i) const { return rows_[i]; }
    // series(k, "mean"|"max"): oldest first into out (Rows() values). Returns the count.
    int Series(HistKey k, bool use_max, double* out) const;
    int SpanMin() const;
    void Clear() { n_ = 0; have_last_t_ = false; }
    // test hooks (parity fixtures restore a memory snapshot)
    void Restore(const HistRow* rows, int n, bool have_last_t, double last_t, uint8_t mask);
    double bucket_s() const { return bucket_s_; }
   private:
    double bucket_s_;
    int keep_;
    HistRow rows_[kMaxKeep];
    int n_ = 0;
    bool have_last_t_ = false;
    double last_t_ = 0;
    uint8_t mask_ = 0;
};

// ---- memory kept across frames -----------------------------------------------------------------------
constexpr int kMaxSilenced = 8;
struct UpdEntry { char hex[8]; double ms; };
struct Memory {
    History hist{60, 60};       // 60 one-minute buckets: aircraft, positions/s
    History hist_fast{5, 60};   // 5 s buckets over 5 min: diagnostics sparklines
    History hist24{1800, 48};   // 30-min buckets over 24 h (feeder)
    bool efb_seen = false, was_airborne = false;
    double last_pos_t = kNull, last_t = kNull;
    double pos_per_s = kNull;
    uint32_t last_frame_seq = 0xFFFFFFFFu;
    char silenced[kMaxSilenced][16] = {};
    int num_silenced = 0;
    UpdEntry* last_upd = nullptr;  // kUiMaxTraffic entries, sorted by hex (storage: UiWork)
    int num_last_upd = 0;
    bool IsSilenced(const char* id) const;
    void Silence(const char* id);
};

// ---- traffic geometry -------------------------------------------------------------------------------
struct TrafficItem {
    const UiTraffic* t = nullptr;
    double n = kNull, e = kNull, dist = kNull, brg = kNull, rel = kNull;
    int trend = 0;  // +1 climbing (> 500 fpm), -1 descending, 0
    bool alert = false, has_pos = false;
};
struct TrafficSet {
    TrafficItem* all = nullptr;     // nearest first (null distances last), kUiMaxTraffic storage
    int num_all = 0;
    int* positioned = nullptr;      // indices into all[] of the items with a position
    int num_positioned = 0;
    int* alerts = nullptr;          // indices into all[] of the traffic alerts
    int num_alerts = 0;
    int nearest = -1;               // index into all[], -1 none
    bool own_air = false;
    int hidden_band = 0;
};

// ---- levels, rows, alerts -------------------------------------------------------------------------
enum class Level : uint8_t { kOff, kOk, kCaution, kWarning };
struct Row {
    char word[8] = "";
    Level level = Level::kOff;
    char short_[8] = "";  // power row only: "13h" / "42m" / "CHG" / "FULL"
};
enum class Sev : uint8_t { kWarning, kCaution, kInfo };
enum class AlertKind : uint8_t { kNone, kTraffic, kPosition, kBattery, kFeeder, kStale };
struct Alert {
    char id[16] = "";
    Sev sev = Sev::kInfo;
    AlertKind kind = AlertKind::kNone;
    char text[64] = "";
    bool sound = false;
    int item = -1;  // traffic alerts: index into TrafficSet::all
};
constexpr int kMaxAlerts = 24;

struct Verdict { bool valid = false, ok = false; char word[8] = ""; char what[64] = ""; };

// Scratch storage the derivation and the screens use (one per device, PSRAM on the ESP32).
struct UiWork {
    TrafficItem all[kUiMaxTraffic];
    int positioned[kUiMaxTraffic];
    int alerts[kUiMaxTraffic];
    UpdEntry last_upd[kUiMaxTraffic];
    UpdEntry last_upd_tmp[kUiMaxTraffic];
    int order[kUiMaxTraffic];      // free for screens (sorting)
    // The GNSS diagnostics page's working set (its facts, sorted satellites and value strings; scr_gnss_diag.cpp
    // checks that they fit): off the main task's 8 KB stack, which the page otherwise filled to its largest frame.
    alignas(8) unsigned char gnss_diag[2048];
};

struct Derived {
    const UiFrame* fr = nullptr;
    Mode mode = Mode::kCockpit;
    bool fixed = false;
    TrafficSet T;
    char clock[8] = "";
    double rx_age = kNull;
    bool stale = false;
    double pos_reports = kNull;
    Row rows[5];  // AUX, GNSS, SUBG (UAT), 2.4G, 1090: status column top to bottom = port LED order
    Row power;
    Alert alerts[kMaxAlerts];
    int num_alerts = 0;
    int warning = -1;          // index into alerts, -1 none
    int num_cautions = 0;
    bool sounding = false;
    Verdict verdict;
    bool net_up = false;
    int num_feeds_down = 0;
    bool ahrs_ok = false;
};

void Derive(const UiFrame& fr, Memory& mem, const Settings& settings, UiWork& work, Derived& D);
// The traffic list alone (also used by Derive); hidden_band etc. filled.
void TrafficOf(const UiFrame& fr, const Settings& settings, UiWork& work, TrafficSet& T);

// ---- LEDs (C3-8 B) ------------------------------------------------------------------------------
enum class LedColor : uint8_t { kOff, kGreen, kOrange, kRed };
struct LedState {
    LedColor ports[5];    // AUX, GNSS, SUBG, 2.4G, 1090
    LedColor buttons[4];  // all four the same
    Level worst;
};
// phase: the 500 ms flash phase (true = on).
LedState LedStateOf(const Derived& D, bool phase);

}  // namespace winglet_ui

#endif  // UI_MODEL_HH_
