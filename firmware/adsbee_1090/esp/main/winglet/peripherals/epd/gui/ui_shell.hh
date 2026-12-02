#ifndef UI_SHELL_HH_
#define UI_SHELL_HH_

#include <cstdint>

#include "canvas.hh"
#include "ui_draw.hh"
#include "ui_frame.hh"
#include "ui_input.hh"
#include "ui_model.hh"

// The Winglet UI shell (port of makeConcept().create() in the simulator's src/concepts/wl/product.js, concept #5):
// navigation stack, the key grammar, the alert layer's key behaviour, the screen table and Render().
//
// Key grammar (C3-13, one on every screen, hints drawn beside the keys):
//   Up / Down   range on the traffic screen; move the selection in lists; previous / next page or aircraft
//   OK          open / select / change the selected setting
//   Back        back one screen; on a home screen it opens the menu
//   hold Back   menu, from anywhere          hold OK   options (light, altitude band, buzzer), from a home;
//                                            on the GNSS diagnostics page: GNSS options (Clear assist data, t-0533)
//   While a Warning sounds, the first press of ANY key only silences it; the banner stays (C1-15 A).
// Events: kPress on the debounced press edge (silencing only), kShort on release before the long-press time,
// kLong once at the long-press time (no kShort follows). See ButtonDebouncer in ui_input.hh.
//
// Pure C++ (no ESP-IDF): the host parity harness drives it with the simulator's fixtures.

namespace winglet_ui {

enum class Key : uint8_t { kUp, kOk, kDown, kBack };
enum class KeyEv : uint8_t { kPress, kShort, kLong };

enum class ScreenId : uint8_t {
    kTraffic, kStatus, kGsum, kGlist, kGcard, kFeeder, kFinfo, kMenu, kSettings, kOptions, kDiag, kAtt,
    kGopts, kGclear, kGresult,  // GNSS options, the clear-assist-data confirm and its result (t-0533)
    kCount, kNone = 0xFF
};
const char* ScreenName(ScreenId s);  // "traffic", "status", ... (the simulator's names)

constexpr int kDiagPages = 5;
extern const char* const kDiagPageNames[kDiagPages];  // Radios, GNSS, Power, Network, Sensors

// Things the UI asks the rest of the device to do (the RP2040 on the device; nothing in the harness).
class DeviceActions {
   public:
    virtual ~DeviceActions() = default;
    // Clear the GNSS receiver's assistance data: AT+GNSS_CLEAR_ASSIST=<id>; the answer comes back in the GnssDiag block
    // (assist_clear_id == id, assist_clear_result).
    virtual void GnssClearAssist(uint8_t id) = 0;
};

// Remembered settings (NVS on the device; the harness keeps them in memory).
class SettingsStore {
   public:
    virtual ~SettingsStore() = default;
    virtual bool Load(Settings& s) = 0;        // false: keep the defaults
    virtual void Save(const Settings& s) = 0;
};

struct UiState {
    Settings settings;
    Memory mem;
    ScreenId stack[8];
    int depth = 0;
    ScreenId screen = ScreenId::kNone;  // kNone = the mode's home
    int range_i = 2;
    int list_sel = 0, list_top = 0;
    char card_hex[8] = "";   // the aircraft shown on the card ("" = none: take list_sel)
    int menu_sel = 0, menu_top = 0, set_sel = 0, opt_sel = 0, diag_page = 0;
    bool gnss_detail = false;  // Diagnostics, GNSS page: OK shows every number (t-0512)
    int gnss_opt_sel = 0;      // GNSS options list (t-0533)
    uint8_t gnss_clear_id = 0; // last clear-assist-data request id (1..255; seeded at random on the device)
    double gnss_clear_t = 0;   // fr.t_unix when it was sent
    bool dirty = true, full = true;
    bool is_home = true, saved_note = false;
    int swallow = -1;        // key whose press only silenced the buzzer (-1 none)
    char last_warn[20] = "";  // warning id + "!" when sounding: a change pushes a frame at once
    bool urgent = false;
};

class Shell;
struct Ctx {
    Canvas* c;          // null in hints() and key()
    const Derived& D;
    UiState& st;
    Shell& nav;
};

struct ScreenDef {
    void (*draw)(Ctx&);
    void (*hints)(Ctx&, Hints&);
    void (*key)(Ctx&, Key);
};

class Shell {
   public:
    // work: scratch storage (PSRAM on the device). store may be null (nothing remembered).
    Shell(UiWork& work, SettingsStore* store, DeviceActions* actions = nullptr);

    void OnKey(Key k, KeyEv ev);
    // True if a long press of k means something on the current screen (Back: the menu, except on the menu; OK: Options
    // on a home screen, GNSS options on the GNSS page). Such a key's short press must wait for the release.
    bool HasLongMeaning(Key k);
    // The debouncer's events for this pass -> OnKey() (t-0560). press_edge: a key with no long-press meaning on the
    // current screen acts on its debounced press edge (as a short press) and is consumed for the rest of the hold;
    // others keep the short press on release. out (optional): bit k = key k fired on its press edge / its release /
    // its long press. Returns true if any key event was handled. Debouncer bit k: 0 Back, 1 Down, 2 OK, 3 Up.
    // preempt (t-0572, needs press_edge): a key WITH a long-press meaning also acts on its press edge; its release then
    // does nothing, and if the hold reaches the long-press time the long press REPLACES the result: the navigation /
    // view state from before the press is restored (NavState), then the long action runs. Only safe because every
    // short action of a key with a long meaning is navigation or view state (Back; OK on a home = Status; OK on the
    // GNSS page = detail on/off); a settings change or a device action is never pre-empted (CanPreempt()).
    struct KeyFires { uint8_t press_edge = 0, release = 0, longp = 0; };
    bool OnKeys(ButtonDebouncer& keys, bool press_edge, KeyFires* out = nullptr, bool preempt = false);
    // The short action of k on the current screen only changes navigation / view state (so it may be pre-empted).
    bool CanPreempt(Key k);
    // Derives the frame and draws the current screen into c (always draws).
    void Render(Canvas& c, const UiFrame& fr);
    // Derives only (no drawing): keeps the alert layer, LEDs and urgent detection current between frames.
    void Update(const UiFrame& fr);

    ScreenId Current() const;
    ScreenId Home() const;
    bool IsHome() const { return st_.is_home; }
    const Derived& D() const { return D_; }
    UiState& state() { return st_; }
    UiWork& work() { return work_; }
    DeviceActions* actions() { return actions_; }
    // A new Warning (or the buzzer state changed) since the last call: push a frame at once.
    bool TakeUrgent() { const bool u = st_.urgent; st_.urgent = false; return u; }
    bool WarningUp() const { return D_.warning >= 0; }
    bool Sounding() const { return D_.sounding; }
    // A screen change or a page drawn whole: the next push is a full refresh.
    bool TakeFull() { const bool f = st_.full; st_.full = false; return f; }
    void GetHints(Hints& h);
    LedState Leds(bool phase) const { return LedStateOf(D_, phase); }
    void SetMode(Mode m);  // test hook

    // navigation (screens call these)
    void Go(ScreenId s);
    void Back();
    void OpenFromMenu(ScreenId s);
    void SettingChanged(SettingId id);

   private:
    // t-0572: what a pre-empted short press may change, restored when its long press completes.
    struct NavState {
        ScreenId stack[8];
        int depth;
        ScreenId screen;
        int range_i, list_sel, list_top;
        char card_hex[8];
        int menu_sel, menu_top, set_sel, opt_sel, diag_page, gnss_opt_sel;
        bool gnss_detail, is_home, saved_note;
    };
    void SaveNav(NavState& n) const;
    void RestoreNav(const NavState& n);
    NavState preempt_nav_{};
    int preempt_bit_ = -1;  // debouncer bit of the key whose short action was pre-empted (-1 none)
    void DeriveFrame(const UiFrame& fr);
    UiWork& work_;
    SettingsStore* store_;
    DeviceActions* actions_;
    UiState st_;
    Derived D_;
    bool have_d_ = false;
};

// ---- helpers shared by screens (product.js) ----------------------------------------------------------
// Aircraft in list order: nearest first, then those without a position by callsign. idx[] = indices into D.T.all.
int SortedAircraft(const Derived& D, int* idx);
// The aircraft on the card: index into the sorted list (or -1). n_out = list length.
int SelectedAircraft(const UiState& st, const Derived& D, int* idx, int* n_out);
// Settings on the Options page (hold OK): cockpit Light, Altitude band, Traffic buzzer; else Light.
int OptionsOf(Mode m, SettingId* out);
extern const char* const kSettingHelp[kNumSettings];
// range hint: In/Out + "5 NM" or "at end"
void RangeHint(const UiState& st, int d, Hint& h);
void SetHint(Hint& h, const char* w, const char* sub = nullptr, const char* hold = nullptr);
// The feeder's web page address: Ethernet, else the joined Wi-Fi network; nullptr when none (scr_feeder.cpp).
const char* FeederIp(const UiFrame& fr);

// the screens (one file each under gui/screens/)
extern const ScreenDef kTrafficScreen, kStatusScreen, kGsumScreen, kGlistScreen, kGcardScreen, kFeederScreen,
    kFinfoScreen, kMenuScreen, kSettingsScreen, kOptionsScreen, kDiagScreen, kAttScreen, kGoptsScreen, kGclearScreen,
    kGresultScreen;
// The GNSS page shows the u-blox diagnostics with data (OK: All / Less, hold OK: GNSS options). scr_diag.cpp.
bool GnssDetailOk(const Ctx& ctx);

}  // namespace winglet_ui

#endif  // UI_SHELL_HH_
