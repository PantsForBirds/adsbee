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

struct Step {
    bool push = false;                   // false: nothing to send (e.g. a redrive settle right after a full)
    bool full = false;                   // Display Mode 1 full refresh (else a Display Mode 2 partial)
    bool write_display_option = false;   // 0x37 <- kLegacyDisplayOption (legacy styles, before a full only)
    const uint8_t* ram24 = nullptr;      // written to 0x24 (new image)
    const uint8_t* ram26 = nullptr;      // written to 0x26 (old image); nullptr = not written
    uint8_t ctrl = 0;                    // 0x22 byte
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

    // The panel content is unknown (boot, Display(), recovery, style change): the next push must be a full.
    void Invalidate() {
        staged_ = false;
        redrive_ = false;
    }
    bool staged() const { return staged_; }

    // Full refresh of `image` that also becomes the partial base.
    Step Rebase(const uint8_t* image, uint8_t full_ctrl) {
        Step s;
        s.push = true;
        s.full = true;
        s.ctrl = full_ctrl;
        s.write_display_option = legacy();
        if (has_history()) {
            memcpy(cur_, image, len_);
            memcpy(prev_, image, len_);
            s.ram24 = s.ram26 = cur_;
        } else {
            s.ram24 = s.ram26 = image;
        }
        staged_ = true;
        redrive_ = false;
        return s;
    }

    // Partial refresh to `image`. Call only when staged() (else Rebase()).
    Step Partial(const uint8_t* image, uint8_t ctrl) {
        Step s;
        s.push = true;
        s.ctrl = ctrl;
        if (!has_history()) {
            s.ram24 = image;
            return s;
        }
        std::swap(cur_, prev_);  // the frame on the panel becomes the old image
        memcpy(cur_, image, len_);
        s.ram24 = cur_;
        if (!legacy()) s.ram26 = prev_;
        redrive_ = true;
        return s;
    }

    // A settle pass for the last pushed frame (`canvas` is only used without history: the legacy re-push).
    Step Settle(const uint8_t* canvas, uint8_t ctrl, SettleKind kind) {
        Step s;
        s.ctrl = ctrl;
        if (!staged_) return s;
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

    const uint8_t* shown() const { return has_history() ? cur_ : nullptr; }      // the last pushed frame
    const uint8_t* before() const { return has_history() ? prev_ : nullptr; }    // the frame before it

   private:
    Style style_ = Style::kFix;
    uint8_t* cur_ = nullptr;
    uint8_t* prev_ = nullptr;
    size_t len_ = 0;
    bool staged_ = false;
    bool redrive_ = false;  // the last push was a partial: cur_ != prev_ is a change that a settle pass may re-drive
};

// Sends one planned push to the controller. Sink: Cmd(uint8_t), Data(uint8_t), Ram(uint8_t bank, const uint8_t*)
// (RAM address counter to (0,0), then the bank command and the whole frame). The driver's Execute() runs this with
// the SPI bus held; the host test records it. Order: 0x37 (legacy, full only), 0x3C (full), 0x26 old, 0x24 new,
// 0x1A = 100 C (fast full 0xD4 only), 0x22, 0x20.
template <typename Sink>
void EmitStep(const Step& step, Sink& sink) {
    if (!step.push) return;
    if (step.write_display_option) {
        sink.Cmd(0x37);
        for (uint8_t v : kLegacyDisplayOption) sink.Data(v);
    }
    if (step.full) {  // border static during partials (vendor 0x3C = 0x80), set with every base refresh
        sink.Cmd(0x3C);
        sink.Data(0x80);
    }
    if (step.ram26 != nullptr) sink.Ram(0x26, step.ram26);
    sink.Ram(0x24, step.ram24);
    if (step.full && step.ctrl == 0xD4) {  // fast full: force 100 C; 0xD4 loads the LUT without re-sensing
        sink.Cmd(0x1A);
        sink.Data(0x64);
        sink.Data(0x00);
    }
    sink.Cmd(0x22);
    sink.Data(step.ctrl);
    sink.Cmd(0x20);
}

}  // namespace epd

#endif  // EPD_RAM_PLAN_HH_
