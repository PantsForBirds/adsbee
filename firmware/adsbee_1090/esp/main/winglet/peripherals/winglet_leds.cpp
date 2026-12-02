#include "winglet_leds.hh"

#include <algorithm>
#include <cmath>

#include <sys/cdefs.h>  // __containerof

#include "esp32_health_monitor.hh"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

static const char* kTag = "WingletLeds";

namespace {

// WS2812 encoder: the pixel bytes (MSB first), then a 280 us low reset. Same waveform as espressif/led_strip 3.0.3
// (led_strip_rmt_encoder.c, Apache-2.0): T0H 0.3 us, T0L 0.9 us, T1H 0.9 us, T1L 0.3 us.
struct Ws2812Encoder {
    rmt_encoder_t base;
    rmt_encoder_handle_t bytes;
    rmt_encoder_handle_t copy;
    int state;
    rmt_symbol_word_t reset_code;
};

size_t Ws2812Encode(rmt_encoder_t* encoder, rmt_channel_handle_t channel, const void* data, size_t size,
                    rmt_encode_state_t* ret_state) {
    Ws2812Encoder* e = __containerof(encoder, Ws2812Encoder, base);
    rmt_encode_state_t session = RMT_ENCODING_RESET;
    int state = RMT_ENCODING_RESET;
    size_t n = 0;
    if (e->state == 0) {
        n += e->bytes->encode(e->bytes, channel, data, size, &session);
        if (session & RMT_ENCODING_COMPLETE) e->state = 1;
        if (session & RMT_ENCODING_MEM_FULL) {
            *ret_state = static_cast<rmt_encode_state_t>(state | RMT_ENCODING_MEM_FULL);
            return n;
        }
    }
    n += e->copy->encode(e->copy, channel, &e->reset_code, sizeof(e->reset_code), &session);
    if (session & RMT_ENCODING_COMPLETE) {
        e->state = 0;
        state |= RMT_ENCODING_COMPLETE;
    }
    if (session & RMT_ENCODING_MEM_FULL) state |= RMT_ENCODING_MEM_FULL;
    *ret_state = static_cast<rmt_encode_state_t>(state);
    return n;
}

esp_err_t Ws2812Reset(rmt_encoder_t* encoder) {
    Ws2812Encoder* e = __containerof(encoder, Ws2812Encoder, base);
    rmt_encoder_reset(e->bytes);
    rmt_encoder_reset(e->copy);
    e->state = 0;
    return ESP_OK;
}

esp_err_t Ws2812Del(rmt_encoder_t* encoder) {
    Ws2812Encoder* e = __containerof(encoder, Ws2812Encoder, base);
    // The bytes and copy encoders are owned (and deleted) by WingletLeds.
    heap_caps_free(e);
    return ESP_OK;
}

}  // namespace

WingletLeds::~WingletLeds() {
    if (chan_ != nullptr) {
        rmt_disable(chan_);
        rmt_del_channel(chan_);
        chan_ = nullptr;
    }
    if (enc_ != nullptr) rmt_del_encoder(enc_);
    if (bytes_enc_ != nullptr) rmt_del_encoder(bytes_enc_);
    if (copy_enc_ != nullptr) rmt_del_encoder(copy_enc_);
    heap_caps_free(pixels_);
}

bool WingletLeds::Init() {
    if (chan_ != nullptr) return true;  // Already initialized.

    num_leds_ = config_.button_backlight_count + config_.port_status_count;
    pixels_ = static_cast<uint8_t*>(heap_caps_calloc(num_leds_ * 3, 1, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    Ws2812Encoder* enc = static_cast<Ws2812Encoder*>(
        heap_caps_calloc(1, sizeof(Ws2812Encoder), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (pixels_ == nullptr || enc == nullptr) {
        ESP_LOGE(kTag, "no internal RAM for the LED buffers");
        heap_caps_free(enc);
        return false;
    }

    const uint32_t res = config_.rmt_resolution_hz;
    rmt_tx_channel_config_t chan_cfg = {};
    chan_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
    chan_cfg.gpio_num = config_.data_pin;
    chan_cfg.mem_block_symbols = config_.rmt_mem_block_symbols;
    chan_cfg.resolution_hz = res;
    chan_cfg.trans_queue_depth = 4;
    chan_cfg.flags.with_dma = config_.rmt_with_dma;
    esp_err_t ret = rmt_new_tx_channel(&chan_cfg, &chan_);

    rmt_bytes_encoder_config_t bytes_cfg = {};
    bytes_cfg.bit0 = {.duration0 = (uint16_t)(0.3 * res / 1000000), .level0 = 1,
                      .duration1 = (uint16_t)(0.9 * res / 1000000), .level1 = 0};
    bytes_cfg.bit1 = {.duration0 = (uint16_t)(0.9 * res / 1000000), .level0 = 1,
                      .duration1 = (uint16_t)(0.3 * res / 1000000), .level1 = 0};
    bytes_cfg.flags.msb_first = 1;  // G7..G0 R7..R0 B7..B0
    if (ret == ESP_OK) ret = rmt_new_bytes_encoder(&bytes_cfg, &bytes_enc_);
    rmt_copy_encoder_config_t copy_cfg = {};
    if (ret == ESP_OK) ret = rmt_new_copy_encoder(&copy_cfg, &copy_enc_);
    if (ret != ESP_OK) {
        ESP_LOGE(kTag, "RMT setup failed: %s", esp_err_to_name(ret));
        heap_caps_free(enc);
        if (bytes_enc_) rmt_del_encoder(bytes_enc_);
        if (copy_enc_) rmt_del_encoder(copy_enc_);
        if (chan_) rmt_del_channel(chan_);
        bytes_enc_ = copy_enc_ = nullptr;
        chan_ = nullptr;
        return false;
    }
    const uint16_t reset_ticks = (uint16_t)(res / 1000000 * 280 / 2);  // 280 us (WS2812B-V5), in two halves
    enc->base.encode = Ws2812Encode;
    enc->base.reset = Ws2812Reset;
    enc->base.del = Ws2812Del;
    enc->bytes = bytes_enc_;
    enc->copy = copy_enc_;
    enc->reset_code = {.duration0 = reset_ticks, .level0 = 0, .duration1 = reset_ticks, .level1 = 0};
    enc_ = &enc->base;
    return true;
}

void WingletLeds::SetPixel(int i, uint32_t r, uint32_t g, uint32_t b) {
    if (i < 0 || i >= num_leds_) return;
    pixels_[i * 3 + 0] = (uint8_t)g;  // GRB
    pixels_[i * 3 + 1] = (uint8_t)r;
    pixels_[i * 3 + 2] = (uint8_t)b;
}

void WingletLeds::Refresh() {
    rmt_transmit_config_t tx = {};
    if (rmt_enable(chan_) != ESP_OK) return;
    if (rmt_transmit(chan_, enc_, pixels_, num_leds_ * 3, &tx) == ESP_OK &&
        rmt_tx_wait_all_done(chan_, config_.rmt_done_timeout_ms) == ESP_ERR_TIMEOUT) {
        // The transfer never finished: count it and reset the channel (rmt_disable stops it and drops the queue).
        Esp32HealthMonitor::NoteTimeout(ESP32Health::kSiteLedRmt);
        ESP_LOGW(kTag, "RMT transfer did not finish in %d ms: channel reset", config_.rmt_done_timeout_ms);
    }
    rmt_disable(chan_);
}

void WingletLeds::SetPixelScaled(int i, const Color& color, float brightness) {
    // Perceived-luma normalization: a WS2812 with all three channels on emits
    // far more light than one channel on, so scaling every color by the same
    // per-channel factor makes white look much brighter than a saturated color.
    // Treat `brightness` (0..1) as a target luma fraction of full white (255):
    // scale each color so its luma hits that target, clamping channels to 255.
    float luma = 0.30f * color.r + 0.59f * color.g + 0.11f * color.b;
    if (luma < 1.0f) luma = 1.0f;  // Avoid divide-by-zero for an all-off color.

    float scale = brightness * 255.0f / luma;
    auto ch = [scale](uint8_t c) -> uint32_t {
        int v = (int)lroundf(c * scale);
        return (uint32_t)std::clamp(v, 0, 255);
    };
    SetPixel(i, ch(color.r), ch(color.g), ch(color.b));
}

void WingletLeds::Render(float ambient_level, const Shade* ports, const Shade* buttons) {
    if (chan_ == nullptr) return;

    ambient_level = std::clamp(ambient_level, 0.0f, 1.0f);
    float brightness = config_.min_brightness +
                       (config_.max_brightness - config_.min_brightness) * ambient_level;
    brightness = std::clamp(brightness, config_.min_brightness, config_.max_brightness);

    auto set = [&](int led, Shade s) {
        switch (s) {
            case Shade::kGreen: SetPixelScaled(led, config_.green_color, brightness); break;
            case Shade::kOrange: SetPixelScaled(led, config_.orange_color, brightness); break;
            case Shade::kRed: SetPixelScaled(led, config_.red_color, brightness); break;
            default: SetPixel(led, 0, 0, 0); break;
        }
    };
    const int n_btn = config_.button_backlight_count;
    for (int i = 0; i < n_btn; i++) set(i, buttons[i]);                           // button backlights
    for (int i = 0; i < config_.port_status_count; i++) set(n_btn + i, ports[i]);  // port-status LEDs

    Refresh();
}
