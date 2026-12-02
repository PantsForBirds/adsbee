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
// with the settings and waveform of espressif/led_strip 3.0.3 (which this
// replaced), so that the end of each transfer is waited for with a timeout:
// led_strip_refresh() waits forever, and a transfer that never completed would
// freeze the main task. A timeout is counted (ESP32Health kSiteLedRmt) and the
// channel is reset.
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

        // RMT backend.
        uint32_t rmt_resolution_hz = 10 * 1000 * 1000;  // 10 MHz
        uint32_t rmt_mem_block_symbols = 64;
        bool     rmt_with_dma = true;
        // 9 LEDs x 24 bits at 1.2 us + 280 us reset = ~0.55 ms per frame.
        int      rmt_done_timeout_ms = 50;
    };

    WingletLeds() : WingletLeds(Config{}) {}
    explicit WingletLeds(const Config& config) : config_(config) {}
    ~WingletLeds();

    WingletLeds(const WingletLeds&)            = delete;
    WingletLeds& operator=(const WingletLeds&) = delete;

    // Creates the RMT-backed LED strip device. Returns true on success.
    bool Init();

    bool IsInitialized() const { return chan_ != nullptr; }

    enum class Shade : uint8_t { kOff, kGreen, kOrange, kRed };

    // Renders one frame:
    //   - ambient_level (0..1) sets the effective brightness.
    //   - ports: port_status_count shades (AUX, GNSS, SUBG, 2.4G, 1090).
    //   - buttons: button_backlight_count shades (all four the same in the UI).
    // No-op if not initialized.
    void Render(float ambient_level, const Shade* ports, const Shade* buttons);

   private:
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
};
