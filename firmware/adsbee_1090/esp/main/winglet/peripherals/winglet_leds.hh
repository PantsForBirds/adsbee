#pragma once

#include <cstdint>

#include "winglet_bsp.hh"
#include "driver/gpio.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"

// WS2812 status-LED strip driver for the ADSBee Winglet.
//
// The strip has two logical groups laid out contiguously:
//   - Button backlights (LEDs 0..button_backlight_count-1): behind the front-
//     panel buttons. All four show the overall state (C3-8 B, t-0473): green =
//     all working, orange = a Caution, red flashing = a Warning (the UI decides,
//     winglet_ui::LedStateOf; the flash phase is the caller's).
//   - Port-status LEDs (the remaining port_status_count LEDs): the left-rail
//     status ports in rail order (AUX, GNSS, SUBG, 2.4G, 1090): green = ok,
//     orange = caution or warning, off = not in use. Same derivation as the
//     status words on the screen, so the two never disagree.
//
// Brightness is auto-scaled from a normalized ambient light level (0 = dark,
// 1 = bright, e.g. Ltr329::GetAmbientLevel()) between [min_brightness,
// max_brightness]. Colors are normalized by perceived luma before scaling so a
// white LED (all three channels) and a single-channel color land at the same
// apparent brightness for a given brightness level (see Render()).
//
// Transmit (t-0532): the RMT channel and the WS2812 encoder are created here
// with the waveform of espressif/led_strip 3.0.3 (which this replaced), so
// that the end of each transfer is waited for with a timeout:
// led_strip_refresh() waits forever, and a transfer that never completed would
// freeze the main task. A timeout is counted (ESP32Health kSiteLedRmt) and the
// channel is reset.
//
// Whole frame in RMT RAM (t-0553): the frame (24 symbols per LED + the reset
// symbol + the end marker) is encoded into the channel's own RMT memory before
// the transfer starts, so no interrupt is needed while it is on the wire. The
// DMA backend that led_strip used (64-symbol buffer = two 32-symbol halves)
// refilled each half from the GDMA interrupt with a 38 us deadline; that
// interrupt is masked while the flash cache is off and runs from flash, so a
// flash operation (or a long critical section) mid-frame sent stale or
// missing bits to LED 2 onwards: AUX (LED 4), normally dark, flickered.
// Frames are sent when the colours change, plus a keep-alive once a second.
//
// This layout, palette, and count are winglet-specific, which is why they live
// here in the driver Config rather than in the shared BSP.
class WingletLeds {
   public:
    struct Color {
        uint8_t r, g, b;
    };

    struct Config {
        gpio_num_t data_pin = WingletBSP::status_led_data_pin;  // WS2812 data line

        int button_backlight_count = 4;  // LEDs 0-3: front-panel button backlights
        int port_status_count      = 5;  // LEDs 4-8: CO/GNSS/SUBG/2.4G/1090 status

        // Effective brightness = clamp(min + (max - min) * ambient, min, max),
        // interpreted as a perceived-luma target (see Render()).
        float min_brightness = 0.02f;  // floor so LEDs never fully turn off
        float max_brightness = 0.4f;   // ceiling — full intensity is too bright

        // Palette — full-range hues; the driver normalizes by luma, so raw
        // brightness differences between colors are equalized at render time.
        Color green_color  = {0, 255, 0};   // ok
        Color orange_color = {255, 85, 0};  // caution (or warning, port LEDs)
        Color red_color    = {255, 0, 0};   // warning (key backlights, flashing)

        // RMT backend. The frame must fit in the channel's RMT memory (blocks of 48 symbols, 8 on the S3, none
        // used by anything else): 9 LEDs x 24 + reset + end marker = 218 symbols -> 5 blocks (240).
        uint32_t rmt_resolution_hz = 10 * 1000 * 1000;  // 10 MHz
        uint32_t rmt_mem_block_symbols = 240;
        // 9 LEDs x 24 bits at 1.2 us + 280 us reset = ~0.54 ms per frame.
        int      rmt_done_timeout_ms = 50;
        // Unchanged frames are re-sent at this interval (keep-alive: restores an LED upset by ESD / a power dip).
        uint32_t keepalive_ms = 1000;
        // A change of brightness alone (ambient light) is sent at most this often.
        uint32_t brightness_min_interval_ms = 250;
    };

    WingletLeds() : WingletLeds(Config{}) {}
    explicit WingletLeds(const Config& config) : config_(config) {}
    ~WingletLeds();

    WingletLeds(const WingletLeds&)            = delete;
    WingletLeds& operator=(const WingletLeds&) = delete;

    // Creates the RMT-backed LED strip device. Returns true on success.
    bool Init();

    bool IsInitialized() const { return chan_ != nullptr; }

    // Counters for AT+WINGLET_TEST=LEDS (t-0553).
    struct Stats {
        uint32_t frames_sent = 0;
        uint32_t frames_skipped = 0;   // Render() with nothing to send
        uint32_t tx_timeouts = 0;      // transfer not done in rmt_done_timeout_ms (channel reset)
        uint32_t tx_errors = 0;        // rmt_enable / rmt_transmit failed
        uint32_t slow_frames = 0;      // transmit -> done longer than kSlowFrameUs
        uint32_t max_frame_us = 0;     // longest transmit -> done
        uint32_t rmt_err_flags = 0;    // frames after which the RMT error interrupt flag was raised
        uint32_t dma_dscr_errs = 0;    // DMA backend only: frames with a GDMA descriptor (owner) error = late refill
    };
    static constexpr uint32_t kSlowFrameUs = 2000;
    const Stats& stats() const { return stats_; }
    void ResetStats() { stats_ = Stats{}; }
    bool UsesDma() const { return with_dma_; }

    // EXPERIMENTAL A/B (t-0553), RAM only: rebuild the channel with the old DMA backend (led_strip's 64-symbol
    // ping-pong buffer, refilled from the GDMA interrupt) or the default one-shot RMT RAM backend.
    bool SetBackend(bool with_dma);
    // Stress: send every Render() (as before t-0553) instead of only changes + keep-alive.
    void SetSendEveryFrame(bool every) { send_every_frame_ = every; }
    bool send_every_frame() const { return send_every_frame_; }

    enum class Shade : uint8_t { kOff, kGreen, kOrange, kRed };

    // Renders one frame:
    //   - ambient_level (0..1) sets the effective brightness.
    //   - ports: port_status_count shades (AUX, GNSS, SUBG, 2.4G, 1090).
    //   - buttons: button_backlight_count shades (all four the same in the UI).
    // No-op if not initialized.
    void Render(float ambient_level, const Shade* ports, const Shade* buttons);

   private:
    bool CreateChannel(bool with_dma);
    void DeleteChannel();

    // Scales a full-range color to the target perceived brightness using luma
    // normalization, then writes it to LED index i.
    void SetPixelScaled(int i, const Color& color, float brightness);

    void SetPixel(int i, uint32_t r, uint32_t g, uint32_t b);
    // Sends the pixel buffer and waits for the end of the transfer, at most rmt_done_timeout_ms.
    void Refresh();

    const Config config_;
    rmt_channel_handle_t chan_ = nullptr;
    rmt_encoder_handle_t bytes_enc_ = nullptr;  // WS2812 bits
    rmt_encoder_handle_t copy_enc_ = nullptr;   // the reset (latch) symbol
    rmt_encoder_handle_t enc_ = nullptr;        // bytes, then reset
    uint8_t* pixels_ = nullptr;                 // GRB, internal RAM (the encoder runs in the RMT ISR)
    int num_leds_ = 0;
    bool with_dma_ = false;

    // Change detection (t-0553): what was last sent and when.
    uint8_t* sent_ = nullptr;     // pixels of the last frame sent
    uint8_t sent_shades_[16] = {};
    bool have_sent_ = false;
    int64_t last_sent_us_ = 0;
    bool send_every_frame_ = false;
    Stats stats_;
};
