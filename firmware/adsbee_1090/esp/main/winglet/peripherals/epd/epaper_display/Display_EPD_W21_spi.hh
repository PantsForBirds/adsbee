#pragma once

#include <cstdint>
#include <optional>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "winglet_bsp.hh"
#include "epd_ram_plan.hh"
#include "peripherals/epd/gui/canvas.hh"
#include "peripherals/fxl6408.hh"

// SSD1680A E-Paper Display Driver
// Datasheet: https://www.waveshare.com/w/upload/7/7f/SSD1680_1.pdf
//
// RST and BUSY are routed through a GPIO expander on this board; provide
// implementations via the Config callbacks. CS and DC are direct GPIO.

class DisplayEpdW21 {
 public:
  static constexpr int kWidth  = 176;
  static constexpr int kHeight = 264;

  // -------------------------------------------------------------------------
  // Configuration — passed to the constructor.
  // -------------------------------------------------------------------------
  struct Config {
    // SPI host the display lives on.
    spi_host_device_t spi_host = WingletBSP::periph_spi_handle;

    // Pin configuration used when Init(true) initialises the bus.
    gpio_num_t mosi_pin        = WingletBSP::periph_spi_mosi_pin;
    gpio_num_t miso_pin        = WingletBSP::periph_spi_miso_pin;
    gpio_num_t clk_pin         = WingletBSP::periph_spi_clk_pin;
    int        max_transfer_sz = WingletBSP::periph_spi_max_transfer_sz;

    // CS and DC are driven directly on these GPIO pins.
    gpio_num_t cs_pin = GPIO_NUM_12;
    gpio_num_t dc_pin = GPIO_NUM_6;

    // SPI clock frequency (Hz). SSD1680 max write speed is 20 MHz (datasheet
    // Table 12-1); read mode (unused here) is limited to 2.5 MHz. If the panel
    // shows corruption at 20 MHz over the FPC/ZIF cable or GPIO-matrix-routed
    // SPI3 pins, fall back to 10 MHz (the IMU's proven rate on this bus).
    int spi_clock_hz = 20 * 1000 * 1000;

    // RST and BUSY are routed through the GPIO expander.
    fxl6408_pin_t rst_pin  = WingletBSP::epd_rst_pin;
    fxl6408_pin_t busy_pin = WingletBSP::epd_busy_pin;

    // LED front light: PWM (LEDC) on this pin; duty cycle sets brightness.
    // The LEDC timer/channel reserved for it come from the BSP (see the private
    // aliases below); the PWM frequency is front-light-specific.
    gpio_num_t front_light_pin    = WingletBSP::epd_front_light_pin;
    // AP3019A maximum CTRL frequency is 2kHz, but using exactly 2kHz causes
    // the chip to fail to boost the output. 1kHz seems to work fine though.
    int        front_light_pwm_hz = 1000;
    // Rev B feeds the RC-filtered PWM into the AP3019A FB pin (CTRL tied high):
    // more duty means a dimmer light and 100% duty is very dim, not off.
    bool       front_light_inverted = false;

    // Front-light auto-brightness "hump" curve, keyed on a normalized ambient
    // level (0 = dark, 1 = bright) — see SetFrontLightForAmbient(). Dim (not
    // full) in darkness for eye comfort, rises to a peak at mid ambient, then
    // ramps back to off once the room lights the panel on its own.
    float front_light_peak_level  = 0.45f;  // ambient level where the light peaks
    float front_light_off_level   = 0.75f;  // ambient level at/above which it is off
    float front_light_dark_bright = 0.15f;  // brightness when fully dark
    float front_light_peak_bright = 0.6f;   // brightness at the peak

    // Drawing canvas orientation/fill. The driver owns a Canvas sized to the
    // panel; ROTATE_270 presents the 176x264 panel as a logical 264x176 upright
    // drawing space. Display() streams the canvas in send-order, so no mirror.
    int      canvas_rotate = winglet_ui::kRotate270;
    uint16_t canvas_fill   = winglet_ui::kWhite;
  };

  // Refresh timing (t-0531), read with AT+WINGLET_TEST=EPD. BUSY time is measured from the activation (0x20) to the
  // first IsBusy()/WaitBusy() that reads the panel idle, so it is an upper bound by the caller's polling interval
  // (poll_gap: the time between two IsBusy() calls while a refresh runs). push: time inside the Display*() call (RAM
  // write + activation). draw: the caller's render time before a push (RecordDraw()).
  enum class RefreshClass : uint8_t { kFull, kPartial, kSettle, kOther, kCount };
  struct TimingStat {
    uint32_t n = 0, last_us = 0, min_us = 0, max_us = 0;
    uint64_t sum_us = 0;
    void Add(uint32_t us) {
      if (n == 0 || us < min_us) min_us = us;
      if (us > max_us) max_us = us;
      last_us = us;
      sum_us += us;
      n++;
    }
    uint32_t mean_us() const { return n ? (uint32_t)(sum_us / n) : 0; }
  };
  struct Timing {
    TimingStat busy[(int)RefreshClass::kCount];
    TimingStat push[(int)RefreshClass::kCount];
    TimingStat poll_gap;
    TimingStat draw;
  };
  const Timing& timing() const { return timing_; }
  void ResetTiming() { timing_ = Timing{}; }
  void RecordDraw(uint32_t us) { timing_.draw.Add(us); }

  // EXPERIMENTAL refresh tuning (t-0531), set with AT+WINGLET_TEST=EPD,... and kept in RAM only (a reboot restores
  // the defaults, which are the shipped behaviour). For judging faster refreshes by eye on a real panel.
  struct Tuning {
    // 0x22 byte for content partials / settle passes on the OTP path: 0xFC (shipped: load temperature + the OTP
    // Display Mode 2 LUT, enable clock + analog, display), 0xCC (reuse the LUT already loaded, still enable clock +
    // analog) or 0x0C (reuse the LUT, skip the enable stages: clock + analog are still on from the last partial).
    // CC / 0C are used only right after another partial (the LUT and analog state are then known); otherwise FC.
    uint8_t partial_ctrl = 0xFC;
    uint8_t settle_ctrl  = 0xFC;
    // Full refresh kind (t-0550; FULL key). kNormal: sensed temperature, OTP Display Mode 1 (0x22 = 0xF4/0xF7).
    // kFast: forced temperature full_temp_c via 0x1A, then 0xD4/0xD7 (GxEPD2 GDEY027T91 useFastFullUpdate and Good
    // Display's fast mode use 100 C). kInverse: the periodic full as two OTP partials (to the inverse of the new frame,
    // then to the new frame); a re-stage with unknown panel content is still a kNormal full.
    enum class FullMode : uint8_t { kNormal = 0, kFast = 1, kInverse = 2 };
    FullMode full_mode = kDefaultFullMode;
    int full_temp_c = kDefaultFullTempC;  // kFast only, 0..127 C
    // kInverse only: every Nth periodic full is the OTP Display Mode 1 full instead (0 = never, 1 = always).
    int deep_every = kDefaultDeepEvery;
    // Analog + oscillator off at the end of each full (0x22 bits 1:0 = 11: 0xF7 / 0xD7, as GxEPD2, Waveshare and Good
    // Display do): the first partial after a full then powers up with its own Display Mode 2 voltages. false = the
    // t-0531..t-0547 behaviour (0xF4 / 0xD4: the full's rails stay up into the next partial). AFTERFULL key.
    bool full_poweroff = true;
    // Analog + oscillator off at the end of every partial / settle pass as well (0xFF; vendor sample style; each
    // partial then pays the booster soft-start). PWROFF key.
    bool part_poweroff = false;
    // Hardware reset + init (Good Display EPD_Dis_Part style) before the first partial after a full. AFTERFULL RESET.
    bool reset_after_full = false;
    // 0x3C border waveform on fulls / on partials (STYLE FIX writes it on every push). 0x80 = VBD at VCOM (not driven);
    // 0x05 = follows LUT1 (white), GxEPD2's value. BORDER key.
    uint8_t full_border = 0x80;
    uint8_t part_border = 0x80;
    // Settle passes after each pushed frame (-1: RefreshPolicy::kSettlePasses). Read by WingletApp.
    int settle_passes = -1;
    // Partial waveform: -1 = OTP (shipped); else a register LUT (PartialLut index: 0 plain, 1 reinforce, 2 fast5hz).
    int lut = -1;
    // Register LUT only: Group0 TP[A] frames (0 = the table's own value).
    uint8_t lut_frames = 0;
    // t-0543 A/B: which panel command sequence and refresh loop (epd_ram_plan.hh). FIX is the shipped default;
    // NEW = t-0465..t-0532 (0x37 write, 0x24-only partials, full on screen change, 6 settle passes); OLD = the
    // original jason/winglet loop (same panel commands as NEW, back-to-back partials, no full after the first).
    epd::Style style = epd::Style::kFix;
    // FIX settle passes: re-drive the last change (0x26 = the frame before it) or hold (0x26 = 0x24).
    epd::SettleKind settle_kind = epd::SettleKind::kRedrive;
    // Content partials between two ghost-clearing full refreshes (-1: RefreshPolicy::kPartialsPerFull).
    int partials_per_full = -1;
    // Key latency (t-0560), read by WingletApp; the defaults are the t-0560 recommendation (all off = t-0550).
    bool key_press_edge  = true;  // PRESSEDGE: keys without a long-press meaning act on the press edge
    int  quiet_ms        = 1500;  // QUIET: no data frame / settle / cleanup while a key is down or this long after
    int  settle_delay_ms = 1200;  // SETTLEDLY: a settle pass waits this long after its push (0: right after it)
    int  clean_idle_ms   = 30000; // CLEANIDLE: ghost-clearing fulls only after the keys were idle this long
    // EXPERIMENTAL (t-0560): stomp a running non-key update when a key frame is ready. ABORT OFF|RST|SWRST:
    // RST pulses the controller's reset line, SWRST sends 0x12 (the datasheet says no command while BUSY; whether
    // it is taken is what this measures). Then re-init (SWRESET + panel config), write 0x26 (ABORTBASE
    // TARGET|PREV|ALL, epd::RamPlan::PartialAfterAbort) and 0x24, start the key frame's partial. One cleanup
    // (periodic full) follows once the keys are idle. A true Display Mode 1 full is aborted only with ABORTFULL ON.
    enum class AbortMode : uint8_t { kOff = 0, kRst = 1, kSwRst = 2 };
    AbortMode abort_mode = AbortMode::kOff;
    epd::RamPlan::AbortBase abort_base = epd::RamPlan::AbortBase::kTarget;
    bool abort_full = false;
    bool abort_key = false;       // ABORTKEY ON: also stomp the previous key frame (fast key bursts)
    int  abort_gap_ms = 2000;     // ABORTGAP: at most one abort per this many ms
    int  abort_rst_low_ms = 2;    // ABORTRST: reset pulse low time (Waveshare 2.7 V2: 2 ms)
    // Key grammar (t-0572), read by WingletApp. PREEMPT ON: a key WITH a long-press meaning (Back = Menu, OK = Options
    // on a home, GNSS options on the GNSS page) also acts on its press edge; a completed hold replaces the result.
    // OFF = t-0560 (those keys act on their release). Needs PRESSEDGE ON.
    bool key_preempt = true;
    // Live backup-attitude page (t-0572; AT+WINGLET_TEST=EPD,ATT,<key>,<value>), read by WingletApp.
    bool att_live = true;            // ATT,LIVE ON|OFF: back-to-back partials while the page is shown (OFF: ~1 Hz content)
    int  att_threshold_cdeg = 20;    // ATT,STEADY: push when pitch/roll differ from the drawn ones by >= this (0.01 deg); 0 = always
    int  att_ramp_dps = 0;           // ATT,RAMP: test input, pitch +-10 / roll +-20 deg triangle at this pitch rate (0 off)
    bool att_force = false;          // ATT,FORCE ON: push even identical frames (bench timing with static AHRS data)
    bool att_ahead = true;           // ATT,AHEAD: draw the next live frame in the last ~draw time of the running partial
    bool att_key_abort = true;       // ATT,KEYABORT: a key stomps a running attitude partial (RST), even with ABORT OFF
    int  att_partials_per_full = 150;  // ATT,PERFULL: live partials between ghost-clearing fulls (0 = none while live)
    int  att_lut = -1;               // ATT,LUT OTP|PLAIN|REINF|FAST5[,frames]: register LUT on the attitude page only
    uint8_t att_lut_frames = 0;
  };
  // Abort statistics (t-0560): AT+WINGLET_TEST=KEYLAT prints them.
  struct AbortStats {
    uint32_t tried = 0, stopped = 0, not_stopped = 0, skipped_gap = 0, skipped_full = 0;
    uint32_t busy_low_in_reset = 0;  // RST: BUSY read low while the reset line was held low
    TimingStat stop;                 // abort start -> BUSY low
    TimingStat reinit;               // abort start -> ready for the key frame (re-init done)
    TimingStat elapsed;              // how far into its waveform the aborted update was
    TimingStat remaining;            // its expected remaining time (typical BUSY of its class - elapsed)
    uint32_t by_class[(int)RefreshClass::kCount] = {};
    TimingStat after;                // BUSY of the key partial pushed right after an abort
    uint32_t recoveries = 0;         // Recover() calls (BUSY stuck / timed out), any cause
  };
  const AbortStats& abort_stats() const { return abort_stats_; }
  void ResetAbortStats() { abort_stats_ = AbortStats{}; }
  // An update is running (activated, not yet seen idle).
  bool RefreshRunning() const { return refresh_pending_; }
  RefreshClass RunningClass() const { return pending_class_; }
  // The running update is a Display Mode 1 (OTP) full, not a partial or an inverse-clean half.
  bool RunningIsMode1Full() const;
  // EXPERIMENTAL (t-0560): abort the running update for a key frame (Tuning::abort_mode). true: the controller
  // stopped and is re-initialised; the next DisplayFast() writes the abort base. false: nothing done (off, not
  // running, a full without ABORTFULL, rate limit) or the controller did not stop (the update runs on; counted).
  // live (t-0572): the running update is a disposable live-attitude partial; with Tuning::att_key_abort it is aborted
  // with RST even when abort_mode is OFF.
  bool AbortForKey(bool live = false);
  // t-0550 defaults (board 2 BUSY: OTP full 1.61 s + 0.14 s power-off at any forced 25..80 C or sensed room
  // temperature, 1.69 s at 100..127 C, 2.09 s at 90 C, 3.73 s at 0..10 C; inverse clean 2 x 0.365 s): the periodic
  // full is the inverse clean, with the OTP full every 4th time (every 100 content partials).
  static constexpr Tuning::FullMode kDefaultFullMode = Tuning::FullMode::kInverse;
  static constexpr int kDefaultFullTempC = 100;
  static constexpr int kDefaultDeepEvery = 4;
  const Tuning& tuning() const { return tuning_; }
  // Bumped whenever a tuning change (or ForceFull()) makes the next push a full re-stage; WingletApp asks for a frame.
  uint32_t restage_seq() const { return restage_seq_; }
  // The next push is a full refresh (OTP, current FULL settings) of whatever is drawn. RAM only, for A/B and timing.
  void ForceFull() {
    plan_.Invalidate();
    reuse_ok_ = false;
    restage_seq_++;
  }
  // The inverse clean (FullMode::kInverse) owes its second push: call PushFollowUp() when the panel is idle.
  bool FollowUpPending() const { return plan_.clean_pending(); }
  void PushFollowUp();
  // Per-push log (t-0550), newest last: activation time, kind, 0x22 byte, BUSY. AT+WINGLET_TEST=EPD,LOG.
  struct PushRecord {
    uint32_t t_ms = 0;     // activation, ms since boot
    uint32_t busy_ms = 0;  // 0 while still running
    uint8_t cls = 0;       // RefreshClass
    uint8_t ctrl = 0;      // 0x22 byte
    uint8_t flags = 0;     // bit0: 0x26 written, bit1: forced temperature, bit2: border written, bit3: hw reset before
  };
  static constexpr int kPushLogLen = 48;
  int push_log_count() const { return push_log_n_ < kPushLogLen ? push_log_n_ : kPushLogLen; }
  // i = 0: oldest kept.
  const PushRecord& push_log(int i) const {
    const int n = push_log_count();
    return push_log_[(push_log_n_ - n + i) % kPushLogLen];
  }
  // Applies new tuning; a waveform-path change makes the next push a (non-blocking) full re-stage.
  void SetTuning(const Tuning& t);

  // Selects which custom partial-refresh LUT DisplayFaster() uploads:
  //   kPlain     — pure differential: only changed pixels are driven (fastest).
  //   kReinforce — also re-drives unchanged pixels each refresh (like the OTP
  //                partial mode) for crisper solids / less ghosting.
  //   kFast5Hz   — like kReinforce but with far fewer drive frames (~5 vs ~14)
  //                to target ~5 Hz refresh. Faster, but weaker drive accumulates
  //                ghosting sooner — pair with a periodic full Display().
  enum class PartialLut { kPlain, kReinforce, kFast5Hz };

  DisplayEpdW21() : DisplayEpdW21(Config{}) {}
  explicit DisplayEpdW21(const Config& config);
  ~DisplayEpdW21();

  DisplayEpdW21(const DisplayEpdW21&)            = delete;
  DisplayEpdW21& operator=(const DisplayEpdW21&) = delete;

  // -------------------------------------------------------------------------
  // Lifecycle
  // -------------------------------------------------------------------------

  // Initialises GPIO, adds the device to the SPI bus, and configures the
  // panel via the hardware init sequence. Pass init_spi_bus=true for the
  // first device on the bus; subsequent devices sharing the same host should
  // pass false (the default).
  bool Init(bool init_spi_bus = false);

  // Removes the device from the SPI bus. If Init(true) was called, the bus
  // is also freed.
  bool Deinit();

  bool IsInitialized() const { return spi_handle_ != nullptr; }

  // -------------------------------------------------------------------------
  // Display control (call only after Init())
  // -------------------------------------------------------------------------
  //
  // The write methods below are NON-BLOCKING: they stream the framebuffer and
  // trigger the refresh, then return immediately while the panel refreshes
  // (BUSY stays high for the duration). The SSD1680 must not be written while a
  // refresh is running (datasheet 0x20: "do not interrupt ... to avoid
  // corruption"), so callers must gate every write on !IsBusy():
  //
  //     if (!epd.IsBusy()) epd.DisplayFast(fb);   // continuous fast updates
  //
  // For a simple synchronous render (e.g. a boot splash) use DisplayBlocking().
  //
  // Ghosting: fast (differential) refreshes accumulate ghosting; intersperse a
  // periodic full Display() to clear it (see DisplayFast notes).

  // True if the panel is mid-refresh (BUSY asserted). Non-blocking; reads BUSY
  // over the GPIO expander (one I2C transaction). Returns true on read failure
  // (fail-safe: callers must not write into a refresh).
  bool IsBusy();

  // The driver-owned drawing canvas (panel-sized). Allocated in Init(); only
  // valid after a successful Init(). Draw into this, then push it with the
  // no-arg Display*() overloads below.
  winglet_ui::Canvas& canvas() { return *canvas_; }

  // Preferred API: push the owned canvas to the panel. Thin wrappers over the
  // uint8_t* overloads using canvas_->data(). See those for refresh semantics.
  void Display() { Display(canvas_->data()); }
  void DisplayBlocking() { DisplayBlocking(canvas_->data()); }
  void DisplayFast() { DisplayFast(canvas_->data()); }
  void DisplayFastRebase() { DisplayFastRebase(canvas_->data()); }
  // A settle pass for the last pushed frame, timed as RefreshClass::kSettle. STYLE FIX: re-drives the pixels the
  // last partial changed (0x26 = the frame before it, 0x24 = the frame; SettleKind::kHold: 0x26 = 0x24). Legacy
  // styles: the frame into 0x24 again. false: nothing to send (no change to re-drive, or not staged).
  bool DisplaySettle();
  // Which image the last push wrote as new / old (host-visible for the A/B readout).
  const epd::RamPlan& plan() const { return plan_; }
  void DisplayFaster(PartialLut lut) { DisplayFaster(canvas_->data(), lut); }

  // Full-screen refresh (fast waveform). This FLASHES/inverts the whole panel
  // and fully clears ghosting — use it to (re)baseline. Returns immediately
  // (non-blocking). Image is kWidth/8 * kHeight bytes, one bit per pixel, in
  // panel order. Calling this invalidates the partial baseline, so the next
  // DisplayFast() re-stages its base image.
  void Display(uint8_t* image);

  // Like Display() but waits for the refresh to complete before returning.
  // For boot/one-shot use where blocking is acceptable.
  void DisplayBlocking(uint8_t* image);

  // True PARTIAL (differential, Display Mode 2) refresh: no full-screen flash,
  // ~0.45 s, non-blocking. STYLE FIX (default, t-0543): writes the frame now on
  // the panel to 0x26 (old) and `image` to 0x24 (new), so the OTP transition
  // waveforms drive exactly the changed pixels. The first call (and the first
  // after Display(), Recover() or a style change) is instead a non-blocking full
  // refresh that stages `image` as the base. Call only when !IsBusy().
  void DisplayFast(uint8_t* image, RefreshClass cls = RefreshClass::kPartial);

  // Full (OTP, flashing) refresh of `image` that also re-stages it as the
  // DisplayFast() base, like DisplayFast()'s first call but NON-BLOCKING (the
  // caller gates on !IsBusy() as for DisplayFast()). Use it for the periodic
  // ghost-clearing full refresh between partials, so the next DisplayFast() is a
  // differential update again (Display() would force a second, blocking re-stage).
  void DisplayFastRebase(uint8_t* image);

  // Like DisplayFast() but uses the vendor's custom partial-refresh waveform
  // LUT (~0.3 s) instead of the controller's built-in OTP partial waveform.
  // The waveform + voltage/timing registers are uploaded from RAM (not OTP) and
  // activated with 0x22=0xCC (vs. DisplayFast()'s 0xFC). The FIRST call stages
  // `image` as the base reference and uploads the LUT once (blocking); each
  // subsequent call is a non-blocking differential update. Same contract as
  // DisplayFast(): call only when !IsBusy() (after the first call), and
  // intersperse a periodic Display() to clear accumulated ghosting.
  //
  // DisplayFast() and DisplayFaster() set conflicting waveform/display-option
  // state, so they are mutually exclusive: switching between them re-stages the
  // base on the next call.
  //
  // `lut` picks the waveform (see PartialLut). Switching `lut` between calls
  // re-stages on the next call (the LUT is uploaded once per init).
  void DisplayFaster(uint8_t* image, PartialLut lut = PartialLut::kPlain);

  // Triggers a full display update sequence and waits for completion.
  void Update();

  // Fills the display with white and performs a full update (non-blocking).
  void WhiteScreen();

  // Powers the analog booster + oscillator back down (0x22=0x83) without driving
  // the panel. The Display*/Trigger* updates leave the booster ON between frames
  // (so rapid refreshes skip the soft-start ramp); call this when continuous fast
  // updates stop so the panel isn't left drawing booster current. Lighter than
  // DeepSleep() — the panel stays awake and ready for the next update.
  void PowerDown();

  // Issues a deep-sleep command. Call Init() to wake the panel.
  void DeepSleep();

  // Performs a hardware reset sequence via the RST callback.
  void HwReset();

  // Blocks until the BUSY pin goes low (panel ready), at most kBusyTimeoutMs.
  // false on timeout: counted (ESP32Health kSiteEpdBusy) and NeedsRecovery()
  // becomes true (t-0532).
  bool WaitBusy();

  // The longest the panel may hold BUSY: a full refresh takes ~2-4 s (longer
  // when cold), the LUT loads in InitFast() a few ms.
  static constexpr uint32_t kBusyTimeoutMs = 10000;

  // A wait or the bus lock timed out since the last Recover(): the panel
  // state is unknown, frames written since may be lost (t-0532).
  bool NeedsRecovery() const { return needs_recovery_; }
  // Hardware reset of the controller and a fresh waveform/partial setup; the
  // next DisplayFast() does a full base refresh. Blocking (bounded waits).
  void Recover();

  // -------------------------------------------------------------------------
  // LED front light (call only after Init())
  // -------------------------------------------------------------------------

  // Sets the front-light brightness. level is clamped to [0.0, 1.0], where
  // 0.0 is off and 1.0 is full brightness (PWM duty cycle = level).
  void SetFrontLight(float level);

  // Sets the front light from a normalized ambient light level (0 = dark, 1 =
  // bright, e.g. Ltr329::GetAmbientLevel()), applying the "hump" auto-brightness
  // curve configured in Config (front_light_*). Dim in darkness, peaks at mid
  // ambient, off in a bright room. Convenience wrapper over SetFrontLight().
  void SetFrontLightForAmbient(float ambient_level);

  // -------------------------------------------------------------------------
  // Low-level write primitives
  // -------------------------------------------------------------------------
  void WriteCommand(uint8_t cmd);
  void WriteData(uint8_t data);

 private:
  // LEDC timer/channel are reserved by the BSP (see winglet_bsp.hh) so all LEDC
  // allocations are visible in one place. Mode and resolution are
  // front-light-specific. ESP32-S3 has only the low-speed mode; 10-bit = 1024
  // brightness steps.
  static constexpr ledc_timer_t     kFrontLightTimer      = WingletBSP::epd_front_light_ledc_timer;
  static constexpr ledc_channel_t   kFrontLightChannel    = WingletBSP::epd_front_light_ledc_channel;
  static constexpr ledc_mode_t      kFrontLightSpeedMode  = LEDC_LOW_SPEED_MODE;
  static constexpr ledc_timer_bit_t kFrontLightResolution = LEDC_TIMER_10_BIT;
  static constexpr uint32_t kFrontLightMaxDuty = (1u << kFrontLightResolution) - 1u;

  void ApplyHwInit();
  void SpiWrite(uint8_t value);

  // Writes a contiguous data buffer in a single SPI transaction (DC must already
  // be high). Used to stream the whole framebuffer at once.
  void SpiWriteBuffer(const uint8_t* data, size_t len);

  // Configures the LEDC timer/channel for the front light and starts it at 0%.
  // Non-fatal: logs and returns false on failure so display Init can continue.
  bool InitFrontLight();

  // Writes the full-refresh trigger commands (0x22=0xF4 / 0x20). Bus must be held.
  void TriggerUpdate();

  // Writes the fast-refresh trigger commands (0x22=0xC4 / 0x20). Bus must be held.
  void TriggerFastUpdate();

  // Writes the partial/differential trigger commands (0x22=0xFC / 0x20). Bus held.
  void TriggerPartialUpdate();

  // Writes the custom-LUT partial trigger commands (0x22=0xCC / 0x20): activate
  // using the register-loaded waveform (no temp/OTP reload), leaving the booster
  // on for the next frame. Bus must be held.
  void TriggerFasterUpdate();

  // Sets the RAM address counter to (0,0) and bursts the whole framebuffer into
  // the given RAM bank (0x24 = BW, 0x26 = "old"/red) in one SPI transaction.
  // Bus must be held.
  void WriteRamFull(uint8_t ram_cmd, const uint8_t* image);

  // Loads the fast (differential) waveform once: HW reset, SWRESET, and the
  // temperature-forced LUT load from the vendor EPD_HW_Init_Fast sequence. Sets
  // fast_ready_. Blocking but short (LUT load, not a panel refresh).
  bool InitFast();

  // Full (OTP, Display Mode 1) refresh of `base` that stages it as the partial
  // base (0x24 = 0x26 = base, border 0x3C=0x80; 0x37 only in the legacy styles).
  // Blocking unless `wait` is false (DisplayFastRebase(): the caller polls IsBusy()).
  bool InitPartial(const uint8_t* base, bool wait = true);

  // Prepares the panel for the vendor custom-LUT partial path (DisplayFaster):
  // HW reset, restore gate/entry/window config, upload the custom waveform LUT
  // and voltage/timing registers (0x32/0x3F/0x03/0x04/0x2C/0x37), lock the
  // border (0x3C=0x80), stage `base` into both RAM banks, and do one clean full
  // refresh to show it. `lut` selects which waveform array is uploaded. Sets
  // faster_ready_ and active_partial_lut_. Blocking (the base full refresh waits).
  bool InitFaster(const uint8_t* base, PartialLut lut);

  // EXPERIMENTAL (Tuning::lut >= 0): non-blocking full refresh of `base` into both RAM banks with the OTP full
  // waveform; the register LUT is uploaded just before the next partial (UploadTunedLut()).
  void RebaseTunedLut(const uint8_t* base);
  void UploadTunedLut();
  // EXPERIMENTAL: register-LUT partial of `image` (Tuning::lut >= 0).
  void DisplayTunedLut(uint8_t* image, RefreshClass cls);
  // The 0x22 byte for a full refresh: 0xF4 / 0xD4 (fast) plus bits 1:0 when Tuning::full_poweroff (FIX only), and the
  // forced temperature for it (-1: sensed).
  uint8_t FullCtrlByte() const;
  int FullForcedTemp() const;
  // The 0x22 byte for a partial / settle pass given the last state (reuse_ok_) and Tuning (part_poweroff).
  uint8_t PartialCtrlByte(RefreshClass cls) const;
  // Hardware reset + SWRESET + panel config + internal temperature sensor, without a LUT load (AFTERFULL RESET).
  void ReinitForPartial();
  // Sends one planned push (0x37 if legacy, 0x3C on a full, 0x26, 0x24, 0x1A on a fast full, 0x22, 0x20).
  void Execute(const epd::Step& step, RefreshClass cls, int64_t start_us);
  // Hardware reset before an OTP refresh when 0x37 may have been overwritten (style change, register LUT).
  void PrepareOtpPath();

  // Timing: call right after an activation (0x20) with the time the Display*() call started.
  void NoteActivation(RefreshClass cls, int64_t push_start_us, uint8_t ctrl = 0, uint8_t flags = 0);
  // Timing: the panel was seen idle at now_us; closes the pending refresh's BUSY time.
  void NoteIdle(int64_t now_us);

  // Acquire/release the shared SPI bus around the EPD's manual-CS sequences so
  // the IMU reader task cannot interleave its transactions mid-frame.
  // The shared Winglet SPI lock (timed) is taken first; when it times out the
  // sequence's SPI writes are skipped (bus_ok_ false) and the panel needs
  // recovery, instead of the main task waiting forever (t-0532).
  void AcquireBus();
  void ReleaseBus();

  const Config config_;
  bool                bus_ok_          = true;   // false between a timed-out AcquireBus() and ReleaseBus()
  bool                needs_recovery_  = false;

  // Panel-sized drawing surface, owned by the driver. Allocated lazily in
  // Init() (so boards that never Init() the display allocate no framebuffer).
  std::optional<winglet_ui::Canvas> canvas_;

  spi_device_handle_t spi_handle_   = nullptr;
  bool                owned_spi_bus_ = false;
  bool                front_light_ready_ = false;  // LEDC configured.
  bool                fast_ready_        = false;  // Fast (Display Mode 1) waveform LUT loaded.
  epd::RamPlan        plan_;                       // partial base + frame history (t-0543)
  bool                reinit_pending_    = false;  // hardware-reset before the next OTP refresh
  bool                faster_ready_      = false;  // Custom-LUT partial staged (LUT + base).
  PartialLut          active_partial_lut_ = PartialLut::kPlain;  // Which LUT InitFaster uploaded.

  Tuning       tuning_;
  bool         reuse_ok_         = false;  // last activation was a partial: its LUT is loaded, clock + analog on
  bool         tuned_lut_ready_  = false;  // RebaseTunedLut() staged the base for the register-LUT path
  bool         tuned_lut_pending_ = false; // ...and its LUT still has to be uploaded

  uint32_t     restage_seq_      = 0;
  bool         reset_before_partial_ = false;
  int          cleans_since_deep_ = 0;  // inverse cleans since the last OTP full (Tuning::deep_every)  // AFTERFULL RESET: a full ran since the last partial
  uint8_t      next_flags_       = 0;          // extra PushRecord flags for the next activation
  PushRecord   push_log_[kPushLogLen];
  int          push_log_n_       = 0;

  Timing       timing_;
  AbortStats   abort_stats_;
  int64_t      last_abort_us_     = 0;
  bool         abort_restage_     = false;  // the next DisplayFast() is PartialAfterAbort()
  bool         PollBusyLow(int max_ms);     // 1 ms polls; true once BUSY reads low
  RefreshClass pending_class_     = RefreshClass::kOther;
  bool         refresh_pending_   = false;  // an activation not yet seen finished
  int64_t      activation_us_     = 0;
  int64_t      last_busy_poll_us_ = 0;      // last IsBusy() while a refresh was pending (0: none yet)
};
