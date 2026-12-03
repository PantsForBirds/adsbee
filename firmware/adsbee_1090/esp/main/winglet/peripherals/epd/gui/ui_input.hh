#ifndef UI_INPUT_HH_
#define UI_INPUT_HH_

#include <cmath>
#include <cstddef>
#include <algorithm>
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
//
// Press-edge keys (t-0560): a key with no long-press meaning on the current screen may act on its press edge; the caller
// then Consume()s it, so neither a short nor a long event follows that hold. contact_ms(k) is the time of the first raw
// sample of the current (or last) press, before debouncing, for the key-latency instrument; raw_down() the raw keys.
// Pre-empted keys (t-0572): a key WITH a long-press meaning may also act on its press edge; the caller then
// SuppressShort()s it: no short event at its release, but its long press still fires (and replaces the result).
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
        glitch_events_ = 0;
        const uint8_t prev = stable_;
        for (int k = 0; k < kNumKeys; k++) {
            const uint8_t m = (uint8_t)(1u << k);
            const bool raw_down = (raw_bits & m) == 0;
            const bool deb_down = (stable_ & m) == 0;
            if (raw_down != deb_down) {
                if (!(pending_ & m)) {  // first sample at the new level: start timing
                    pending_ |= m;
                    change_ms_[k] = now_ms;
                    if (raw_down) contact_ms_[k] = now_ms;
                } else if (now_ms - change_ms_[k] >= kDebounceMs) {  // held long enough: accept
                    pending_ &= (uint8_t)~m;
                    stable_ ^= m;
                    if (raw_down) {
                        down_ms_[k] = now_ms;
                        long_fired_ &= (uint8_t)~m;
                        no_short_ &= (uint8_t)~m;
                    } else if (!(long_fired_ & m) && !(no_short_ & m)) {
                        short_events_ |= m;  // released before the long-press time
                    }
                }
            } else {
                if ((pending_ & m) && !deb_down) glitch_events_ |= m;  // a contact shorter than kDebounceMs (t-0589)
                pending_ &= (uint8_t)~m;  // bounced back: discard the candidate change
            }
            if ((stable_ & m) == 0 && !(long_fired_ & m) && now_ms - down_ms_[k] >= kLongPressMs) {
                long_fired_ |= m;
                long_press_events_ |= m;
            }
        }
        press_events_ = (uint8_t)(prev & ~stable_ & 0x0F);
        raw_down_ = (uint8_t)(~raw_bits & 0x0F);
        return stable_;
    }

    // The keys in mask are handled for this hold (press-edge action): no short or long event follows until released.
    void Consume(uint8_t mask) { long_fired_ |= (uint8_t)(mask & 0x0F); }
    // The keys in mask acted on their press edge but keep their long press (t-0572): no short event at the release.
    void SuppressShort(uint8_t mask) { no_short_ |= (uint8_t)(mask & 0x0F); }
    // Raw keys down at the last Update() (bit k = key k), before debouncing.
    uint8_t raw_down() const { return raw_down_; }
    // First raw sample of key k's current / last press (ms, the Update() clock).
    uint32_t contact_ms(int k) const { return contact_ms_[k]; }

    uint8_t stable() const { return stable_; }
    // Keys pressed (debounced press edge) on the last Update() (bit k = key k).
    uint8_t press_events() const { return press_events_; }
    // Keys whose long press was recognised on the last Update() (bit k = key k).
    uint8_t long_press_events() const { return long_press_events_; }
    // Keys released on the last Update() before their long press fired: a short press (bit k = key k).
    uint8_t short_events() const { return short_events_; }
    // Keys whose contact ended before kDebounceMs on the last Update() (rejected glitches, t-0589).
    uint8_t glitch_events() const { return glitch_events_; }

   private:
    uint8_t stable_ = 0xFF;  // all released (active-low)
    uint8_t pending_ = 0;
    uint8_t long_fired_ = 0;
    uint8_t no_short_ = 0;
    uint8_t long_press_events_ = 0;
    uint8_t short_events_ = 0;
    uint8_t press_events_ = 0;
    uint8_t glitch_events_ = 0;
    uint8_t raw_down_ = 0;
    uint32_t contact_ms_[kNumKeys] = {};
    uint32_t change_ms_[kNumKeys] = {};
    uint32_t down_ms_[kNumKeys] = {};
};

// kSettle: a settle pass for the last pushed frame (no new content; DisplayEpdW21::DisplaySettle()).
enum class RefreshKind { kNone, kPartial, kFull, kSettle };

// Decides how to push a newly drawn frame to the e-paper panel:
//   - kFull on the first frame (and on a screen change only with set_full_on_screen_change(true), the
//     t-0465..t-0532 behaviour; by default a screen change is a partial, as in the original loop, t-0543);
//   - kPartial right away for the first frame after a key press (NoteInput()), a screen change or a new
//     Warning / buzzer change (NoteUrgent(), t-0473): such redraws bypass the rate cap and the dirty check;
//   - for data-driven redraws: kNone when the last pushed change was less than
//     kMinRefreshIntervalMs ago (new content at most ~1 Hz); kFull once kPartialsPerFull partials
//     have accumulated (clears ghosting; input-driven partials count too), but never while a
//     Warning is up (the flash would hide it; t-0473); kNone
//     when the frame is identical to the one last pushed (dirty check); else kPartial.
// A frame skipped by the rate cap stays dirty and is pushed on a later call.
// WantsFrame() tells the caller whether drawing a frame now is worthwhile, so the
// screen is drawn (and hashed) at about the refresh cap rather than every loop.
//
// Settle passes (t-0528, reworked t-0543): after a pushed partial, kSettlePasses more refreshes run
// back to back (as fast as the panel allows): the caller asks TakeSettlePass() whenever the panel is
// idle and it is not drawing a frame, and on true calls DisplaySettle(), which re-drives the pixels
// the last partial changed (old RAM = the frame before it). A partial whose old RAM is right already
// gives those pixels the full transition waveform, so one pass is enough to deepen them; the t-0528
// passes re-pushed the same image as old and new, which drives only the weak "unchanged" waveforms.
// No settle passes follow a full refresh (it ends at full contrast) unless set_settle_after_full(true)
// (t-0528 behaviour, for the A/B hook). A new pushed frame restarts the count; once it runs out a
// static screen goes quiet. Settle passes do not count toward kPartialsPerFull, and an owed full
// refresh waits until settling ends unless new content arrives first.
//
// Key latency (t-0560). The panel cannot take a key frame while it runs another update, so three knobs keep it idle
// when a key press is likely (all 0 = the t-0543..t-0550 behaviour, the built-in default; WingletApp sets them from the
// EPD tuning hook, whose defaults are the t-0560 recommendation):
//   quiet_ms:        while a key is down (raw, before debouncing) and for quiet_ms after the last key activity, no
//                    data-driven frame, settle pass or ghost-clearing full is started (the frame stays owed). Key frames
//                    and urgent frames (Warnings) are not held.
//   settle_delay_ms: a settle pass waits until settle_delay_ms after the push it re-drives; above the ~1 s content cap
//                    it runs only once the content has stopped changing, so a steady 1 Hz content stream costs one
//                    partial per second instead of a partial + a settle (half the time the panel is busy).
//   clean_idle_ms:   a ghost-clearing full (inverse clean / OTP full) starts only when no key was touched for this long.
// NoteAbort(): a key frame stomped on a running update (EXPERIMENTAL ABORT): one cleanup (the periodic full) is owed
// and runs once the keys have been idle for clean_idle_ms.
//
// Live page (t-0572, the backup attitude page): set_live(screen) names a screen whose content is pushed as fast as the
// panel allows. While it is shown (and was the last pushed screen), a frame is wanted whenever the caller says new
// content is due (set_live_due(): the attitude moved, or the steady-attitude interval passed): no ~1 Hz content cap,
// no quiet window, no settle passes. A frame identical to the last pushed one is not pushed (unless the caller forces
// it, for timing on a static bench). The ghost-clearing full comes every live_partials_per_full live partials (not
// every kPartialsPerFull: at ~2.7 Hz that would flash every 9 s); live partials still count toward the next cleanup,
// so leaving the page after a long stay owes the periodic full as usual.
class RefreshPolicy {
   public:
    static constexpr uint32_t kNoTime = 0xFFFFFFFFu;
    static constexpr int kCleanCeilingFactor = 4;  // CLEANIDLE never defers a periodic full past 4 periods
    static constexpr uint32_t kMinRefreshIntervalMs = 1000;  // new content at most ~1 Hz (keys exempt)
    static constexpr int kPartialsPerFull = 25;               // full refresh every N content partials
    // Settle passes after each pushed partial: each re-drives that partial's changed pixels once more.
    // t-0528 had 6 passes of the unchanged image (weak "hold" drive, visible as six refreshes).
    static constexpr int kSettlePasses = 1;
    // Screen changes as partials (the original loop; with the old image right they reach full contrast).
    static constexpr bool kFullOnScreenChange = false;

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
    // A key press or an urgent change is waiting for its frame (the caller may draw it before the panel is idle).
    bool input_pending() const { return input_pending_; }

    bool WantsFrame(int screen, uint32_t now_ms) const {
        if (!have_last_ || input_pending_ || screen != last_screen_) return true;
        if (IsLive(screen)) return live_due_;
        if (Quiet(now_ms)) return false;  // a data-driven frame waits for the keys to go quiet
        return now_ms - last_draw_ms_ >= kMinRefreshIntervalMs;
    }

    // Call when the panel is idle and WantsFrame() is false: true = push the canvas again as a
    // partial refresh now (it still holds the last pushed frame). Counts the pass. now_ms = kNoTime: no
    // quiet / delay check (the t-0543 behaviour).
    bool TakeSettlePass(uint32_t now_ms = kNoTime) {
        if (settle_left_ <= 0 || !canvas_is_last_) return false;
        if (now_ms != kNoTime && (Quiet(now_ms) || now_ms - last_refresh_ms_ < settle_delay_ms_)) return false;
        settle_left_--;
        return true;
    }

    // Keys (t-0560): call every pass with the raw keys down and whether a key event was handled.
    void NoteKeys(uint8_t raw_down, bool event, uint32_t now_ms) {
        keys_down_ = raw_down != 0;
        if (keys_down_ || event) {
            last_key_ms_ = now_ms;
            have_key_ = true;
        }
    }
    // A key is down, or the last key activity was less than quiet_ms ago.
    bool Quiet(uint32_t now_ms) const {
        return quiet_ms_ > 0 && (keys_down_ || (have_key_ && now_ms - last_key_ms_ < quiet_ms_));
    }
    bool KeyIdleFor(uint32_t now_ms, uint32_t ms) const {
        return !keys_down_ && (!have_key_ || now_ms - last_key_ms_ >= ms);
    }
    void set_quiet_ms(uint32_t ms) { quiet_ms_ = ms; }
    void set_settle_delay_ms(uint32_t ms) { settle_delay_ms_ = ms; }
    void set_clean_idle_ms(uint32_t ms) { clean_idle_ms_ = ms; }
    uint32_t quiet_ms() const { return quiet_ms_; }
    // A running update was aborted for a key frame: owe one ghost-clearing full (cleanup) once the keys are idle.
    void NoteAbort() { owe_cleanup_ = true; }
    bool owes_cleanup() const { return owe_cleanup_; }
    int settle_passes_left() const { return settle_left_; }
    // EXPERIMENTAL (t-0531 tuning hook): settle passes per pushed frame, 0..12; default kSettlePasses.
    void set_settle_passes(int n) { settle_passes_ = n < 0 ? 0 : (n > 12 ? 12 : n); }
    int settle_passes() const { return settle_passes_; }
    // A/B hook (t-0543): the t-0465..t-0532 behaviour is full on screen change + settle passes after a full.
    void set_full_on_screen_change(bool on) { full_on_screen_change_ = on; }
    void set_settle_after_full(bool on) { settle_after_full_ = on; }
    // Content partials per ghost-clearing full (<= 0: never; the original loop had none).
    void set_partials_per_full(int n) { partials_per_full_ = n; }
    // Live page (t-0572): screen = the live screen id (-1: none); due = new live content is worth a push now.
    void set_live(int screen) { live_screen_ = screen; }
    void set_live_due(bool due) { live_due_ = due; }
    bool live_due() const { return live_due_; }
    void set_live_force(bool on) { live_force_ = on; }  // push live frames even when identical (bench timing)
    void set_live_partials_per_full(int n) { live_partials_per_full_ = n; }
    bool IsLive(int screen) const { return live_screen_ >= 0 && screen == live_screen_; }
    // The last Decide() pushed a live frame (not a key / urgent frame, not a full).
    bool last_was_live() const { return last_live_; }

    RefreshKind Decide(uint32_t frame_hash, int screen, uint32_t now_ms, bool warning_up = false) {
        last_draw_ms_ = now_ms;
        canvas_is_last_ = have_last_ && frame_hash == last_hash_;
        RefreshKind kind;
        last_live_ = false;
        if (!have_last_ || (screen != last_screen_ && full_on_screen_change_)) {
            kind = RefreshKind::kFull;
        } else if (input_pending_ || screen != last_screen_) {
            kind = RefreshKind::kPartial;
        } else if (IsLive(screen)) {
            // live page: no cap, no settle passes; a periodic full every live_partials_per_full live partials
            if (!live_due_) return RefreshKind::kNone;
            if (frame_hash == last_hash_ && !live_force_) return RefreshKind::kNone;
            if (live_partials_per_full_ > 0 && live_since_full_ >= live_partials_per_full_ && !warning_up) {
                kind = RefreshKind::kFull;
            } else {
                kind = RefreshKind::kPartial;
                last_live_ = true;
            }
        } else if (now_ms - last_refresh_ms_ < kMinRefreshIntervalMs) {
            return TakeSettlePass(now_ms) ? RefreshKind::kSettle : RefreshKind::kNone;
        } else if ((owe_cleanup_ || (partials_per_full_ > 0 && partials_since_full_ >= partials_per_full_)) &&
                   !warning_up &&
                   (KeyIdleFor(now_ms, clean_idle_ms_) ||
                    // ceiling: after 4x the period of partials (100) the cleanup runs at the next key pause anyway
                    (partials_per_full_ > 0 && partials_since_full_ >= kCleanCeilingFactor * partials_per_full_ &&
                     !Quiet(now_ms))) &&
                   (frame_hash != last_hash_ || settle_left_ <= 0)) {
            kind = RefreshKind::kFull;  // owed full: with new content, or once settling has ended
        } else if (frame_hash == last_hash_) {
            return TakeSettlePass(now_ms) ? RefreshKind::kSettle : RefreshKind::kNone;
        } else {
            kind = RefreshKind::kPartial;
        }
        input_pending_ = false;
        partials_since_full_ = (kind == RefreshKind::kFull) ? 0 : partials_since_full_ + 1;
        live_since_full_ = (kind == RefreshKind::kFull) ? 0 : live_since_full_ + (last_live_ ? 1 : 0);
        if (kind == RefreshKind::kFull) owe_cleanup_ = false;
        have_last_ = true;
        canvas_is_last_ = true;
        settle_left_ = ((kind == RefreshKind::kFull && !settle_after_full_) || IsLive(screen)) ? 0 : settle_passes_;
        last_hash_ = frame_hash;
        last_screen_ = screen;
        last_refresh_ms_ = now_ms;
        return kind;
    }

   private:
    bool have_last_ = false;
    bool input_pending_ = false;
    bool canvas_is_last_ = false;  // the canvas holds the last pushed frame (a settle pass may re-push it)
    uint32_t last_hash_ = 0;
    int last_screen_ = -1;
    uint32_t last_refresh_ms_ = 0;
    uint32_t last_draw_ms_ = 0;
    int partials_since_full_ = 0;
    int settle_left_ = 0;
    int settle_passes_ = kSettlePasses;
    bool full_on_screen_change_ = kFullOnScreenChange;
    bool settle_after_full_ = false;
    int partials_per_full_ = kPartialsPerFull;
    // t-0560 key latency (0 = off, the built-in default).
    uint32_t quiet_ms_ = 0, settle_delay_ms_ = 0, clean_idle_ms_ = 0;
    uint32_t last_key_ms_ = 0;
    bool have_key_ = false, keys_down_ = false, owe_cleanup_ = false;
    // t-0572 live page
    int live_screen_ = -1;
    bool live_due_ = false, live_force_ = false, last_live_ = false;
    int live_partials_per_full_ = 0, live_since_full_ = 0;
};

// Live attitude page (t-0572, t-0577): when is a new attitude frame worth a push? The base is the attitude DRAWN in
// the frame now on the glass (Drawn() at draw time, Pushed() when that frame is pushed), not a sample taken later.
// moved = pitch or roll differs from it by >= threshold (0.2 deg; heading is not drawn on the page): due at once,
// whenever the panel can take a frame. Otherwise, after steady_ms (~1 Hz), a frame is due only if the attitude
// differs by >= a quarter of the threshold (a slow drift still shows). While the attitude is still (at_rest: since
// t-0580 the page's own Still(), not the AHRS rest detector), only a change >= rest_threshold (0.5 deg) is due and
// there is no fallback: the attitude of a still board wanders by a few hundredths, which must not keep the panel
// refreshing. A move of still_band_cdeg ends Still() at once.
// threshold_cdeg 0 = every frame (as fast as the panel allows).
// The not-valid attitude page's content key (t-0579): 0 while valid; else the reason, the whole seconds left and the
// whole-degree pitch / roll readouts it prints, so the page is pushed when any of them changes.
inline int AttTag(bool valid, int reason, double left_s, double pitch, double roll) {
    if (valid) return 0;
    const int l = left_s > 0 ? (int)std::ceil(left_s) : 0;
    const int p = (int)std::lround(pitch) & 0x1FF, r = (int)std::lround(roll) & 0x1FF;
    return 1 + ((((reason & 3) * 64 + (l & 63)) * 512 + p) * 512 + r) % 0x3FFFFFFF;
}

struct LiveAttitude {
    static constexpr int kDefaultThresholdCdeg = 20;  // 0.2 deg pitch or roll (t-0572: 0.5 vs the pushed sample)
    static constexpr uint32_t kDefaultSteadyMs = 1000;
    static constexpr int kDefaultRestThresholdCdeg = 50;
    int threshold_cdeg = kDefaultThresholdCdeg;
    int rest_threshold_cdeg = kDefaultRestThresholdCdeg;
    uint32_t steady_ms = kDefaultSteadyMs;
    bool have = false;
    double pitch = 0, roll = 0;          // on the glass
    uint32_t pushed_ms = 0, moved_ms = 0;  // last push; last push of a moved attitude
    bool pending = false;                // a drawn frame waits for its push
    double pend_pitch = 0, pend_roll = 0;
    bool pend_moved = false;
    // t-0579: what else the attitude page shows (0 = the attitude; otherwise the not-valid text: reason, countdown
    // and whole-degree readouts, see AttTag()). A different tag than the one on the glass is due at once.
    int tag = 0, pend_tag = 0;
    static bool Beyond(double a, double b, double t) { return a - b >= t - 1e-9 || b - a >= t - 1e-9; }  // 1e-9: 10.2 - 10
    // The attitude differs from the one on the glass by the threshold (or none is on the glass, or no threshold).
    bool Moved(double p, double r, bool valid) const {
        if (!have || threshold_cdeg <= 0) return true;
        if (!valid) return false;
        const double t = threshold_cdeg / 100.0;
        return Beyond(p, pitch, t) || Beyond(r, roll, t);
    }
    bool Due(double p, double r, bool valid, uint32_t now_ms, bool at_rest = false, int page_tag = 0) const {
        if (have && page_tag != tag) return true;
        if (page_tag != 0) return false;  // the not-valid page changes only with its tag
        if (at_rest && have && threshold_cdeg > 0) {
            const double t = std::max(threshold_cdeg, rest_threshold_cdeg) / 100.0;
            return valid && (Beyond(p, pitch, t) || Beyond(r, roll, t));
        }
        if (Moved(p, r, valid)) return true;
        if (now_ms - pushed_ms < steady_ms || !valid) return false;
        const double t = threshold_cdeg / 400.0;
        return Beyond(p, pitch, t) || Beyond(r, roll, t);
    }
    // A frame showing (p, r) was drawn; it reaches the glass with the next Pushed().
    void Drawn(double p, double r, bool valid, int page_tag = 0) {
        pend_tag = page_tag;
        pend_moved = Moved(p, r, valid) || (have && page_tag != tag);
        pend_pitch = p;
        pend_roll = r;
        pending = true;
    }
    // The drawn frame was pushed. Returns false for a steady (fallback) frame.
    bool Pushed(uint32_t now_ms) {
        if (!pending) return false;
        const bool moved = pend_moved;
        have = true;
        pitch = pend_pitch;
        roll = pend_roll;
        tag = pend_tag;
        pushed_ms = now_ms;
        if (moved) moved_ms = now_ms;
        pending = false;
        return moved;
    }
    // Live (the attitude moved within the last steady_ms) or steady.
    bool Moving(uint32_t now_ms) const { return have && now_ms - moved_ms < steady_ms; }

    // t-0580: is the attitude itself still? Track() every time the newest attitude is read; Still() = it stayed within
    // still_band_cdeg (0.3 deg) on pitch and roll for still_ms (1.5 s). This, not the AHRS rest detector, selects the
    // quiet rule of Due(): the AHRS one (gyro < 2 deg/s per axis for 1.5 s, made for learning the gyro bias) also
    // holds while a hand tilts the unit slowly, and the page then waited for 0.5 deg with no fallback (~1 frame/s, or
    // none at all). A truly still unit (noise / tremor of a few hundredths) is still after 1.5 s: quiet as before.
    static constexpr int kDefaultStillBandCdeg = 30;
    static constexpr uint32_t kDefaultStillMs = 1500;
    int still_band_cdeg = kDefaultStillBandCdeg;
    uint32_t still_ms = kDefaultStillMs;
    bool track_have = false;
    double anchor_pitch = 0, anchor_roll = 0;
    uint32_t anchor_ms = 0;
    void Track(double p, double r, bool valid, uint32_t now_ms) {
        if (!valid) return;
        const double b = still_band_cdeg / 100.0;
        if (!track_have || Beyond(p, anchor_pitch, b) || Beyond(r, anchor_roll, b)) {
            track_have = true;
            anchor_pitch = p;
            anchor_roll = r;
            anchor_ms = now_ms;
        }
    }
    bool Still(uint32_t now_ms) const { return track_have && now_ms - anchor_ms >= still_ms; }
};

}  // namespace winglet_ui

#endif  // UI_INPUT_HH_
