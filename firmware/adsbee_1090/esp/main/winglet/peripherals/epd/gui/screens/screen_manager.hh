#ifndef SCREEN_MANAGER_HH_
#define SCREEN_MANAGER_HH_

#include <cstdint>

#include "canvas.hh"
#include "frame_sources.hh"
#include "ui_frame.hh"
#include "ui_input.hh"
#include "ui_shell.hh"

// ESP-IDF side of the Winglet UI (concept #5 port, t-0473): gathers the application's live values into a UiFrame,
// feeds the debounced key events to the UI shell (ui_shell.hh, pure C++, parity-tested on the host), and exposes
// what app_main needs for the panel refresh and the LEDs. The UI itself (model, screens, drawing) lives in
// gui/ui_*.cpp and gui/screens/scr_*.cpp.

class AircraftDictionary;
class Bq27427;
class Mp2722;
class SensorFusion;
class Spl06003;
class Ltr329;
class CommsManager;

namespace winglet_ui {

// Everything the UI reads from the application, gathered by app_main once per loop.
struct UiSources {
    const AircraftDictionary& dict;            // traffic + Mode S / UAT counts
    const void* rx_metrics;                    // const AircraftDictionary::Metrics* from the RP2040 (GNSS, message rates)
    const void* rp2040_status;                 // const ObjectDictionary::RP2040DeviceStatus* (ownship position)
    const GnssDiag* gnss_diag;                 // latest GNSS diagnostics block from the RP2040, null before the first
    double gnss_diag_age_s;                    // seconds since it arrived
    const Bq27427& bq;
    const Mp2722& mp;
    const SensorFusion& fusion;
    const Spl06003& spl;
    const Ltr329& ltr;
    CommsManager& comms;
    bool sd_mounted;
    char board_rev_letter;                     // 'A' / 'B'
    uint32_t now_ms;                           // monotonic
};

class ScreenManager {
   public:
    ScreenManager() = default;
    ~ScreenManager();

    // Allocates the UI's working storage (traffic list, scratch: ~120 KB) in PSRAM, never in internal DMA RAM
    // (note winglet-esp32-internal-ram-budget-t-0455). store may be null (settings not remembered). False on failure.
    bool Init(SettingsStore* store, DeviceActions* actions = nullptr);
    bool IsInitialized() const { return shell_ != nullptr; }

    // Key events from the debouncer (call after ButtonDebouncer::Update each loop). Returns true if a key was
    // handled (the next frame is pushed at once: RefreshPolicy::NoteInput()).
    // press_edge (t-0560): keys without a long-press meaning on the current screen act on the press edge (Shell::OnKeys).
    bool HandleKeys(ButtonDebouncer& keys, bool press_edge = false, Shell::KeyFires* fires = nullptr,
                    bool preempt = false);
    // Live attitude page (t-0572): copy the newest fused attitude into the frame right before a draw (the frame is
    // otherwise rebuilt only every kUpdateMs), so the pushed picture is the sample of this loop pass.
    void RefreshAhrs(const SensorFusion& fusion);
    // The attitude in the frame (for the live page's steady check).
    double ahrs_pitch() const { return frame_.ahrs.pitch_deg; }
    double ahrs_roll() const { return frame_.ahrs.roll_deg; }
    double ahrs_heading() const { return frame_.ahrs.heading_deg; }
    bool ahrs_valid() const { return frame_.ahrs.valid; }
    // The attitude page's content key beyond the attitude (t-0579: the not-valid text), see AttTag().
    int ahrs_tag() const {
        const auto& a = frame_.ahrs;
        return AttTag(a.valid, a.invalid_reason, a.invalid_left_s, a.pitch_deg, a.roll_deg);
    }
    // Test input (t-0577, AT+WINGLET_TEST=EPD,ATT,RAMP): the frame shows this attitude instead of the fusion's.
    void set_ahrs_test(bool on, double pitch_deg = 0, double roll_deg = 0) {
        ahrs_test_ = on;
        test_pitch_ = pitch_deg;
        test_roll_ = roll_deg;
    }

    // Rebuilds the UiFrame from the sources and re-derives (alerts, LEDs) at most every kUpdateMs; returns true if a
    // new Warning appeared or the buzzer state changed (push at once: RefreshPolicy::NoteUrgent()).
    bool Update(const UiSources& src);
    static constexpr uint32_t kUpdateMs = 200;

    // Draws the current screen (full frame) into c.
    void Draw(Canvas& c);

    int current_screen() const { return shell_ ? (int)shell_->Current() : 0; }
    int home_screen() const { return shell_ ? (int)shell_->Home() : 0; }
    bool warning_up() const { return shell_ && shell_->WarningUp(); }
    bool buzzer_wanted() const { return shell_ && shell_->Sounding(); }  // NEVER drive the buzzer in development
    // Range of the traffic screen in NM (terrain loading).
    int range_nm() const;
    LedState Leds(bool phase) const;
    // The UI's settings (front light level); null before Init().
    const Settings* settings() const { return shell_ ? &shell_->state().settings : nullptr; }

   private:
    void BuildFrame(const UiSources& src);
    void FillAhrs(const SensorFusion& fusion);
    bool ahrs_test_ = false;
    double test_pitch_ = 0, test_roll_ = 0;
    Shell* shell_ = nullptr;
    UiWork* work_ = nullptr;
    UiTraffic* traffic_ = nullptr;
    UiFrame frame_;
    UtcClock utc_;               // GNSS UTC anchored to now_ms (clock, history buckets)
    LastMessageAge rx_age_;      // newest message over the dictionary, kept across pruning
    uint32_t last_update_ms_ = 0;
    bool have_frame_ = false;
};

}  // namespace winglet_ui

#endif  // SCREEN_MANAGER_HH_
