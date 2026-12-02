#ifndef EPD_RAM_PLAN_HH_
#define EPD_RAM_PLAN_HH_

// What the SSD1680 gets on each e-paper push: which image goes into RAM 0x24 ("new", BW) and 0x26 ("old", red),
// whether the display-option register 0x37 is written, and the 0x22 update-control byte (t-0543).
//
// Why this matters (SSD1680 Rev 0.14 Table 6-5 / 0x22 / 0x37; GDEY027T91 OTP waveform):
//   - Display Mode 2 (partial, 0x22 bit 3) picks the waveform of every pixel from its (old, new) bit pair:
//     LUT0 = black->black, LUT1 = black->white, LUT2 = white->black, LUT3 = white->white. Only LUT1/LUT2 carry the
//     strong transition drive; LUT0/LUT3 are the "unchanged" waveforms. So the old RAM must hold what the panel shows,
//     or the changed pixels get the unchanged waveform (weak) and pixels that did not change get a transition.
//   - Display Mode 1 (full, 0xF4/0xD4) uses the new RAM only.
//   - 0x37 bytes B..F[3:0] are the per-waveform-setting display-mode flags the OTP waveform search uses ("search LUT
//     in OTP according to temperature and display mode selection", ds 6.9); byte F[6] is RAM ping-pong. The driver
//     inherited a 0x37 write (00 00 00 00 00 40 ...) from the Waveshare 2.9" V2 REGISTER-LUT partial routine, where
//     the LUT comes from 0x32 and the flags do not matter. On this panel's OTP path it overwrites the panel's own
//     display-option flags. Neither maintained driver for this panel (GxEPD2 GDEY027T91, Waveshare EPD_2in7_V2)
//     writes 0x37.
//
// Styles (AT+WINGLET_TEST=EPD,STYLE,FIX|NEW|OLD; FIX is the default):
//   kFix: 0x37 never written. Every partial writes the previous frame to 0x26 and the new frame to 0x24, so the
//         transition waveforms drive exactly the pixels that changed, whatever the controller's ping-pong does.
//         A full refresh writes the frame to both. A settle pass re-drives the last change: 0x26 = the frame before
//         it, 0x24 = the frame (kRedrive), or holds (0x26 = 0x24 = the frame, kHold).
//   kNew: what t-0465..t-0532 sent: 0x37 written before each full, 0x24 only for partials and settle passes (the
//         controller's ping-pong supplies the old image).
//   kOld: same panel commands as kNew (the original jason/winglet driver); WingletApp drives it like the original
//         loop (back-to-back partials, no full refreshes after the first, screen changes as partials).
//
// t-0550 additions (kFix only; the legacy styles keep their exact bytes):
//   - 0x3C (border) is written on every push: Options::full_border on a full, Options::part_border otherwise, so a
//     hardware reset between pushes (POR 0x3C = 0xC0, HiZ) cannot leave the border floating.
//   - A full may force the temperature register (0x1A) for the OTP waveform search: Rebase(..., forced_temp_c).
//   - Inverse clean ("flash" clean in two Display Mode 2 pushes, ~2 partials long): CleanStart() drives every pixel
//     to the inverse of the new frame (0x26 = the frame on the panel, 0x24 = ~new), CleanFinish() drives every pixel
//     to the new frame (0x26 = ~new, 0x24 = new). Unchanged pixels make a full round trip (X -> ~X -> X, DC balanced);
//     changed pixels hold in the first push and make one transition in the second. No settle pass follows.
//
// Header-only and free of ESP-IDF so the host test (gui/tools/test_epd_plan.cpp) can check every push.

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <utility>

namespace epd {

enum class Style : uint8_t { kFix = 0, kNew = 1, kOld = 2 };
enum class SettleKind : uint8_t { kRedrive = 0, kHold = 1 };

// The 0x37 payload the legacy styles write before a full refresh (copied from the Waveshare 2.9" V2 LUT routine).
inline constexpr uint8_t kLegacyDisplayOption[10] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00};

struct Options {
    uint8_t full_border = 0x80;  // 0x3C on a full refresh (0x80: VBD = VCOM, border not driven)
    uint8_t part_border = 0x80;  // 0x3C on partials, settle passes and the inverse clean
};

struct Step {
    bool push = false;                   // false: nothing to send (e.g. a redrive settle right after a full)
    bool full = false;                   // Display Mode 1 full refresh (else a Display Mode 2 partial)
    bool write_display_option = false;   // 0x37 <- kLegacyDisplayOption (legacy styles, before a full only)
    const uint8_t* ram24 = nullptr;      // written to 0x24 (new image)
    const uint8_t* ram26 = nullptr;      // written to 0x26 (old image); nullptr = not written
    uint8_t ctrl = 0;                    // 0x22 byte
    int16_t border = -1;                 // 0x3C value; -1 = not written
    int16_t temp = -1;                   // 0x1A value in deg C (forced temperature for the OTP search); -1 = not written
};

class RamPlan {
   public:
    // a, b: two frame-sized buffers owned by the caller (PSRAM on the device). Without them (nullptr) every style
    // falls back to writing the caller's image to 0x24 only (no history to write as the old image).
    void Attach(uint8_t* a, uint8_t* b, size_t len) {
        cur_ = a;
        prev_ = b;
        len_ = (a && b) ? len : 0;
        Invalidate();
    }
    bool has_history() const { return len_ != 0; }
    void set_style(Style s) { style_ = s; }
    Style style() const { return style_; }
    bool legacy() const { return style_ != Style::kFix; }
    void set_options(const Options& o) { opt_ = o; }
    const Options& options() const { return opt_; }

    // The panel content is unknown (boot, Display(), recovery, style change): the next push must be a full.
    void Invalidate() {
        staged_ = false;
        redrive_ = false;
        clean_pending_ = false;
    }
    bool staged() const { return staged_; }

    // Full refresh of `image` that also becomes the partial base. forced_temp_c >= 0: write 0x1A first (the ctrl
    // byte must then not load the sensed temperature, bit 5 clear, e.g. 0xD4/0xD7).
    Step Rebase(const uint8_t* image, uint8_t full_ctrl, int forced_temp_c = -1) {
        Step s;
        s.push = true;
        s.full = true;
        s.ctrl = full_ctrl;
        s.write_display_option = legacy();
        s.border = legacy() ? 0x80 : opt_.full_border;
        if (forced_temp_c >= 0) s.temp = (int16_t)(forced_temp_c > 127 ? 127 : forced_temp_c);
        clean_pending_ = false;
        if (has_history()) {
            memcpy(cur_, image, len_);
            memcpy(prev_, image, len_);
            s.ram24 = s.ram26 = cur_;
        } else {
            s.ram24 = s.ram26 = image;
        }
        staged_ = true;
        redrive_ = false;
        last_full_ = true;
        return s;
    }

    // Partial refresh to `image`. Call only when staged() (else Rebase()).
    Step Partial(const uint8_t* image, uint8_t ctrl) {
        Step s;
        s.push = true;
        s.ctrl = ctrl;
        if (!legacy()) s.border = opt_.part_border;
        if (!has_history()) {
            s.ram24 = image;
            return s;
        }
        // The frame on the panel becomes the old image (after an unfinished CleanStart() the panel shows prev_).
        if (!clean_pending_) std::swap(cur_, prev_);
        memcpy(cur_, image, len_);
        s.ram24 = cur_;
        if (!legacy()) s.ram26 = prev_;
        redrive_ = true;
        clean_pending_ = false;
        last_full_ = false;
        return s;
    }

    // A settle pass for the last pushed frame (`canvas` is only used without history: the legacy re-push).
    Step Settle(const uint8_t* canvas, uint8_t ctrl, SettleKind kind) {
        Step s;
        s.ctrl = ctrl;
        if (!legacy()) s.border = opt_.part_border;
        if (!staged_ || clean_pending_) return s;
        if (!has_history()) {
            s.push = true;
            s.ram24 = canvas;
            return s;
        }
        if (legacy()) {  // the t-0528 settle pass: the same frame again into 0x24
            s.push = true;
            s.ram24 = cur_;
            return s;
        }
        if (kind == SettleKind::kRedrive) {
            if (!redrive_) return s;  // right after a full refresh there is no change to re-drive
            s.push = true;
            s.ram24 = cur_;
            s.ram26 = prev_;
            return s;
        }
        s.push = true;
        s.ram24 = s.ram26 = cur_;
        return s;
    }

    // Inverse clean, first push (FIX with history only; else falls back to Rebase-free partial semantics: nothing).
    Step CleanStart(const uint8_t* image, uint8_t ctrl) {
        Step s;
        s.ctrl = ctrl;
        if (legacy() || !has_history() || !staged_) return s;
        s.push = true;
        s.border = opt_.part_border;
        for (size_t i = 0; i < len_; i++) prev_[i] = (uint8_t)~image[i];  // prev_ = ~new; cur_ = the frame shown
        s.ram26 = cur_;
        s.ram24 = prev_;
        clean_pending_ = true;
        redrive_ = false;
        last_full_ = false;
        return s;
    }
    // Inverse clean, second push: from ~new to new. Nothing (push = false) unless CleanStart() was the last push.
    Step CleanFinish(uint8_t ctrl) {
        Step s;
        s.ctrl = ctrl;
        if (!clean_pending_) return s;
        s.push = true;
        s.border = opt_.part_border;
        for (size_t i = 0; i < len_; i++) cur_[i] = (uint8_t)~prev_[i];
        s.ram26 = prev_;
        s.ram24 = cur_;
        clean_pending_ = false;
        last_full_ = false;
        redrive_ = false;  // every pixel was just driven: nothing to re-drive
        return s;
    }
    bool clean_pending() const { return clean_pending_; }

    // EXPERIMENTAL (t-0560): a partial to `image` right after the running update was aborted (controller reset mid
    // waveform), so the glass is somewhere between that update's old (0x26) and new (0x24) image. base picks the old
    // image written to 0x26: kTarget = the aborted update's new image (pixels it was changing and the key frame keeps
    // are treated as done), kPrev = its old image (they are driven again), kAll = the inverse of `image` (every pixel
    // is driven: strongest, flashes the whole screen like half an inverse clean). After an aborted full refresh the
    // glass is unknown: always kAll. A cleanup (ghost-clearing full) should follow once the UI is idle.
    enum class AbortBase : uint8_t { kTarget = 0, kPrev = 1, kAll = 2 };
    Step PartialAfterAbort(const uint8_t* image, uint8_t ctrl, AbortBase base) {
        if (!has_history() || legacy() || !staged_) return Partial(image, ctrl);
        Step s;
        s.push = true;
        s.ctrl = ctrl;
        s.border = opt_.part_border;
        if (last_full_) base = AbortBase::kAll;
        if (base == AbortBase::kAll) {
            memcpy(cur_, image, len_);
            for (size_t i = 0; i < len_; i++) prev_[i] = (uint8_t)~image[i];
        } else {
            // The aborted push wrote 0x24 = cur_ and 0x26 = prev_, except an aborted CleanStart (0x24 = prev_ = ~new,
            // 0x26 = cur_ = the frame shown before it).
            const uint8_t* target = clean_pending_ ? prev_ : cur_;
            const uint8_t* old = clean_pending_ ? cur_ : prev_;
            const uint8_t* keep = base == AbortBase::kTarget ? target : old;
            if (keep == cur_) std::swap(cur_, prev_);  // prev_ = the chosen old image
            memcpy(cur_, image, len_);
        }
        s.ram24 = cur_;
        s.ram26 = prev_;
        clean_pending_ = false;
        redrive_ = true;
        last_full_ = false;
        return s;
    }

    const uint8_t* shown() const { return has_history() ? cur_ : nullptr; }      // the last pushed frame
    const uint8_t* before() const { return has_history() ? prev_ : nullptr; }    // the frame before it

   private:
    Style style_ = Style::kFix;
    uint8_t* cur_ = nullptr;
    uint8_t* prev_ = nullptr;
    size_t len_ = 0;
    bool staged_ = false;
    bool redrive_ = false;  // the last push was a partial: cur_ != prev_ is a change that a settle pass may re-drive
    bool clean_pending_ = false;  // CleanStart() was pushed; CleanFinish() owes the second push
    bool last_full_ = false;      // the last push was Rebase() (a Display Mode 1 full)
    Options opt_;
};

// 0x22 bytes (t-0550). Bits: 7 clock on, 6 analog on, 5 load temperature, 4 load LUT, 3 Display Mode 2, 2 display,
// 1 analog off, 0 clock/OSC off (ds 0x22; bit 3 = mode 2, see SSD1680_LUT_FORMAT.md 5 note).
//   full:    0xF4 sensed / 0xD4 forced temperature (0x1A first); | 0x03 = power off after (0xF7 / 0xD7: GxEPD2,
//            Waveshare, Good Display). The legacy styles keep 0xF4 / 0xD4.
//   partial: base (0xFC, or a tuning CC/0C right after a partial); | 0x03 when every partial powers off (0xFF).
enum class FullKind : uint8_t { kSensed = 0, kForcedTemp = 1 };
inline uint8_t FullCtrl(FullKind k, bool power_off, bool legacy) {
    uint8_t c = k == FullKind::kForcedTemp ? 0xD4 : 0xF4;
    if (power_off && !legacy) c |= 0x03;
    return c;
}
inline uint8_t PartialCtrl(uint8_t base, bool power_off, bool legacy) {
    return (power_off && !legacy) ? (uint8_t)(base | 0x03) : base;
}
// FullMode kInverse: is this periodic full the OTP Display Mode 1 one? `since` = inverse cleans since the last OTP
// full; every Nth periodic full is an OTP full (deep_every 4: clean, clean, clean, OTP; 1 = always OTP; 0 = never).
inline bool DeepFullDue(int since, int deep_every) { return deep_every > 0 && since + 1 >= deep_every; }
// After an activation with this byte, are clock + analog still on (and the LUT it loaded still in place)?
inline bool LeavesAnalogOn(uint8_t ctrl) { return (ctrl & 0x03) == 0; }  // bits 1:0 = the power-off stages

// Sends one planned push to the controller. Sink: Cmd(uint8_t), Data(uint8_t), Ram(uint8_t bank, const uint8_t*)
// (RAM address counter to (0,0), then the bank command and the whole frame). The driver's Execute() runs this with
// the SPI bus held; the host test records it. Order: 0x37 (legacy, full only), 0x3C (Step::border), 0x26 old,
// 0x24 new, 0x1A (Step::temp: forced temperature for a fast full), 0x22, 0x20.
template <typename Sink>
void EmitStep(const Step& step, Sink& sink) {
    if (!step.push) return;
    if (step.write_display_option) {
        sink.Cmd(0x37);
        for (uint8_t v : kLegacyDisplayOption) sink.Data(v);
    }
    if (step.border >= 0) {  // legacy: 0x80 with every full; FIX: Options::full_border / part_border on every push
        sink.Cmd(0x3C);
        sink.Data((uint8_t)step.border);
    }
    if (step.ram26 != nullptr) sink.Ram(0x26, step.ram26);
    sink.Ram(0x24, step.ram24);
    if (step.temp >= 0) {  // forced temperature (12-bit, 1/16 C: A = whole degrees, B = 0); ctrl must not re-sense
        sink.Cmd(0x1A);
        sink.Data((uint8_t)step.temp);
        sink.Data(0x00);
    }
    sink.Cmd(0x22);
    sink.Data(step.ctrl);
    sink.Cmd(0x20);
}

}  // namespace epd

#endif  // EPD_RAM_PLAN_HH_
