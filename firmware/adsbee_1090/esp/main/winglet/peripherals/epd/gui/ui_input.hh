#ifndef UI_INPUT_HH_
#define UI_INPUT_HH_

#include <cstddef>
#include <cstdint>

// Pure (no ESP-IDF, no I/O) helpers for the Winglet UI loop, kept header-only so
// they can be unit tested on the host (gui/tools/test_ui_input.cpp):
//   - ButtonDebouncer: per-key debounce of the raw front-panel bits + long-press events.
//   - RefreshPolicy:   decides none / partial / full e-paper refresh for each drawn frame.

namespace winglet_ui {

// Debounces the 4 active-low front-panel keys (Expander B bits 0-3). A key's
// debounced level changes only after the raw level has differed from it for
// kDebounceMs (filters the Rev A flash-CS glitches on bit 0). The debounced bits
// keep the raw active-low convention, so ScreenManager::HandleButtons() is fed them
// unchanged and short presses still fire on the (debounced) press edge.
//
// press_events(): keys whose debounced press edge happened on the last Update() (the edge
// ScreenManager acts on); app_main uses it to refresh the panel at once after a key press.
//
// Long press: a key held down (debounced) for kLongPressMs raises one event bit in
// long_press_events() on that Update() call only (one event per hold).
//
// Key grammar (C3-13, t-0473): the UI acts on
//   press_events()        debounced press edge: only silences a sounding Warning
//   short_events()        debounced release of a key that did NOT reach the long-press time
//   long_press_events()   once at kLongPressMs; no short event follows that hold
// so a hold of OK opens Options without first opening the status page.
class ButtonDebouncer {
   public:
    static constexpr uint32_t kDebounceMs = 25;
    static constexpr uint32_t kLongPressMs = 800;
    static constexpr int kNumKeys = 4;

    // raw_bits: active-low key bits as read; now_ms: monotonic time. Returns the
    // debounced active-low bits (bits 4-7 are passed through as 1 = released).
    uint8_t Update(uint8_t raw_bits, uint32_t now_ms) {
        long_press_events_ = 0;
        short_events_ = 0;
        const uint8_t prev = stable_;
        for (int k = 0; k < kNumKeys; k++) {
            const uint8_t m = (uint8_t)(1u << k);
            const bool raw_down = (raw_bits & m) == 0;
            const bool deb_down = (stable_ & m) == 0;
            if (raw_down != deb_down) {
                if (!(pending_ & m)) {  // first sample at the new level: start timing
                    pending_ |= m;
                    change_ms_[k] = now_ms;
                } else if (now_ms - change_ms_[k] >= kDebounceMs) {  // held long enough: accept
                    pending_ &= (uint8_t)~m;
                    stable_ ^= m;
                    if (raw_down) {
                        down_ms_[k] = now_ms;
                        long_fired_ &= (uint8_t)~m;
                    } else if (!(long_fired_ & m)) {
                        short_events_ |= m;  // released before the long-press time
                    }
                }
            } else {
                pending_ &= (uint8_t)~m;  // bounced back: discard the candidate change
            }
            if ((stable_ & m) == 0 && !(long_fired_ & m) && now_ms - down_ms_[k] >= kLongPressMs) {
                long_fired_ |= m;
                long_press_events_ |= m;
            }
        }
        press_events_ = (uint8_t)(prev & ~stable_ & 0x0F);
        return stable_;
    }

    uint8_t stable() const { return stable_; }
    // Keys pressed (debounced press edge) on the last Update() (bit k = key k).
    uint8_t press_events() const { return press_events_; }
    // Keys whose long press was recognised on the last Update() (bit k = key k).
    uint8_t long_press_events() const { return long_press_events_; }
    // Keys released on the last Update() before their long press fired: a short press (bit k = key k).
    uint8_t short_events() const { return short_events_; }

   private:
    uint8_t stable_ = 0xFF;  // all released (active-low)
    uint8_t pending_ = 0;
    uint8_t long_fired_ = 0;
    uint8_t long_press_events_ = 0;
    uint8_t short_events_ = 0;
    uint8_t press_events_ = 0;
    uint32_t change_ms_[kNumKeys] = {};
    uint32_t down_ms_[kNumKeys] = {};
};

enum class RefreshKind { kNone, kPartial, kFull };

// Decides how to push a newly drawn frame to the e-paper panel:
//   - kFull on the first frame and on a screen change;
//   - kPartial right away for the first frame after a key press (NoteInput()) or a new Warning /
//     buzzer change (NoteUrgent(), t-0473): such redraws bypass the rate cap and the dirty check;
//   - for data-driven redraws: kNone when the last refresh was less than
//     kMinRefreshIntervalMs ago (<= ~1 Hz); kFull once kPartialsPerFull partials
//     have accumulated (clears ghosting; input-driven partials count too), but never while a
//     Warning is up (the flash would hide it; t-0473); kNone
//     when the frame is identical to the one last pushed (dirty check); else kPartial.
// A frame skipped by the rate cap stays dirty and is pushed on a later call.
// WantsFrame() tells the caller whether drawing a frame now is worthwhile, so the
// screen is drawn (and hashed) at about the refresh cap rather than every loop.
class RefreshPolicy {
   public:
    static constexpr uint32_t kMinRefreshIntervalMs = 1000;  // partial refreshes at most ~1 Hz
    static constexpr int kPartialsPerFull = 25;               // full refresh every N partials

    // FNV-1a over the framebuffer: the dirty check without a second frame copy.
    static uint32_t HashFrame(const uint8_t* data, size_t len) {
        uint32_t h = 2166136261u;
        for (size_t i = 0; i < len; i++) h = (h ^ data[i]) * 16777619u;
        return h;
    }

    // A key press was handled: draw and push the next frame without waiting for the cap.
    void NoteInput() { input_pending_ = true; }
    // A new Warning, or the buzzer started / stopped: push the next frame at once (BUILD_SPEC §7).
    void NoteUrgent() { input_pending_ = true; }

    bool WantsFrame(int screen, uint32_t now_ms) const {
        return !have_last_ || input_pending_ || screen != last_screen_ ||
               now_ms - last_draw_ms_ >= kMinRefreshIntervalMs;
    }

    RefreshKind Decide(uint32_t frame_hash, int screen, uint32_t now_ms, bool warning_up = false) {
        last_draw_ms_ = now_ms;
        RefreshKind kind;
        if (!have_last_ || screen != last_screen_) {
            kind = RefreshKind::kFull;
        } else if (input_pending_) {
            kind = RefreshKind::kPartial;
        } else if (now_ms - last_refresh_ms_ < kMinRefreshIntervalMs) {
            return RefreshKind::kNone;
        } else if (partials_since_full_ >= kPartialsPerFull && !warning_up) {
            kind = RefreshKind::kFull;
        } else if (frame_hash == last_hash_) {
            return RefreshKind::kNone;
        } else {
            kind = RefreshKind::kPartial;
        }
        input_pending_ = false;
        partials_since_full_ = (kind == RefreshKind::kFull) ? 0 : partials_since_full_ + 1;
        have_last_ = true;
        last_hash_ = frame_hash;
        last_screen_ = screen;
        last_refresh_ms_ = now_ms;
        return kind;
    }

   private:
    bool have_last_ = false;
    bool input_pending_ = false;
    uint32_t last_hash_ = 0;
    int last_screen_ = -1;
    uint32_t last_refresh_ms_ = 0;
    uint32_t last_draw_ms_ = 0;
    int partials_since_full_ = 0;
};

}  // namespace winglet_ui

#endif  // UI_INPUT_HH_
