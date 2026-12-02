#include "winglet_leds.hh"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <sys/cdefs.h>  // __containerof

#include "esp32_health_monitor.hh"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "soc/gdma_struct.h"
#include "soc/rmt_struct.h"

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
    DeleteChannel();
    if (enc_ != nullptr) rmt_del_encoder(enc_);
    if (bytes_enc_ != nullptr) rmt_del_encoder(bytes_enc_);
    if (copy_enc_ != nullptr) rmt_del_encoder(copy_enc_);
    heap_caps_free(pixels_);
    heap_caps_free(sent_);
}

namespace {
// The RMT / GDMA interrupt flags the driver does not use, read after each frame as glitch evidence (t-0553).
constexpr uint32_t kRmtTxErrBits = 0xF0u;              // ch0..3_err_int_raw: TX channel memory read error
constexpr uint32_t kRmtDmaFailBit = 1u << 28;          // ch3_dma_access_fail_int_raw: DMA could not feed the channel
constexpr uint32_t kGdmaOutDscrErrBit = 1u << 2;       // out_dscr_err: descriptor still owned by the CPU (late refill)
constexpr uint32_t kGdmaPeriRmt = 9;                   // GDMA peri_sel value of the RMT
int RmtGdmaChannel() {
    for (int i = 0; i < 5; i++)
        if (GDMA.channel[i].out.peri_sel.sel == kGdmaPeriRmt) return i;
    return -1;
}
}  // namespace

void WingletLeds::DeleteChannel() {
    if (chan_ == nullptr) return;
    rmt_disable(chan_);  // ESP_ERR_INVALID_STATE if already disabled: harmless
    rmt_del_channel(chan_);
    chan_ = nullptr;
}

bool WingletLeds::CreateChannel(bool with_dma) {
    rmt_tx_channel_config_t chan_cfg = {};
    chan_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
    chan_cfg.gpio_num = config_.data_pin;
    // DMA: led_strip's 64-symbol ping-pong buffer (A/B only). RMT RAM: the whole frame in the channel's memory.
    chan_cfg.mem_block_symbols = with_dma ? 64 : config_.rmt_mem_block_symbols;
    chan_cfg.resolution_hz = config_.rmt_resolution_hz;
    chan_cfg.trans_queue_depth = 4;
    chan_cfg.flags.with_dma = with_dma;
    esp_err_t ret = rmt_new_tx_channel(&chan_cfg, &chan_);
    if (ret != ESP_OK) {
        ESP_LOGE(kTag, "RMT channel (%s) failed: %s", with_dma ? "DMA" : "RAM", esp_err_to_name(ret));
        chan_ = nullptr;
        return false;
    }
    with_dma_ = with_dma;
    have_sent_ = false;  // send the next frame at once
    return true;
}

bool WingletLeds::SetBackend(bool with_dma) {
    if (enc_ == nullptr) return false;
    DeleteChannel();
    if (CreateChannel(with_dma)) return true;
    CreateChannel(!with_dma);  // back to the other one rather than no LEDs
    return false;
}

bool WingletLeds::Init() {
    if (chan_ != nullptr) return true;  // Already initialized.

    num_leds_ = config_.button_backlight_count + config_.port_status_count;
    // 24 symbols per LED + the reset symbol + the end marker must fit in the RMT memory: no refill mid-frame.
    const int frame_symbols = num_leds_ * 24 + 2;
    if (num_leds_ > (int)sizeof(sent_shades_) || frame_symbols > (int)config_.rmt_mem_block_symbols) {
        ESP_LOGE(kTag, "%d LEDs (%d symbols) do not fit in %u RMT symbols", num_leds_, frame_symbols,
                 (unsigned)config_.rmt_mem_block_symbols);
        return false;
    }
    pixels_ = static_cast<uint8_t*>(heap_caps_calloc(num_leds_ * 3, 1, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    sent_ = static_cast<uint8_t*>(heap_caps_calloc(num_leds_ * 3, 1, MALLOC_CAP_8BIT));
    Ws2812Encoder* enc = static_cast<Ws2812Encoder*>(
        heap_caps_calloc(1, sizeof(Ws2812Encoder), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (pixels_ == nullptr || sent_ == nullptr || enc == nullptr) {
        ESP_LOGE(kTag, "no internal RAM for the LED buffers");
        heap_caps_free(enc);
        return false;
    }

    const uint32_t res = config_.rmt_resolution_hz;
    rmt_bytes_encoder_config_t bytes_cfg = {};
    bytes_cfg.bit0 = {.duration0 = (uint16_t)(0.3 * res / 1000000), .level0 = 1,
                      .duration1 = (uint16_t)(0.9 * res / 1000000), .level1 = 0};
    bytes_cfg.bit1 = {.duration0 = (uint16_t)(0.9 * res / 1000000), .level0 = 1,
                      .duration1 = (uint16_t)(0.3 * res / 1000000), .level1 = 0};
    bytes_cfg.flags.msb_first = 1;  // G7..G0 R7..R0 B7..B0
    esp_err_t ret = rmt_new_bytes_encoder(&bytes_cfg, &bytes_enc_);
    rmt_copy_encoder_config_t copy_cfg = {};
    if (ret == ESP_OK) ret = rmt_new_copy_encoder(&copy_cfg, &copy_enc_);
    if (ret != ESP_OK || !CreateChannel(false)) {
        ESP_LOGE(kTag, "RMT setup failed: %s", esp_err_to_name(ret));
        heap_caps_free(enc);
        if (bytes_enc_) rmt_del_encoder(bytes_enc_);
        if (copy_enc_) rmt_del_encoder(copy_enc_);
        bytes_enc_ = copy_enc_ = nullptr;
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
    if (rmt_enable(chan_) != ESP_OK) {
        stats_.tx_errors++;
        return;
    }
    const int gdma_ch = with_dma_ ? RmtGdmaChannel() : -1;
    RMT.int_clr.val = kRmtTxErrBits | kRmtDmaFailBit;  // flags no driver interrupt uses
    if (gdma_ch >= 0) GDMA.channel[gdma_ch].out.int_clr.val = kGdmaOutDscrErrBit;
    const int64_t t0 = esp_timer_get_time();
    esp_err_t ret = rmt_transmit(chan_, enc_, pixels_, num_leds_ * 3, &tx);
    if (ret == ESP_OK) ret = rmt_tx_wait_all_done(chan_, config_.rmt_done_timeout_ms);
    const uint32_t us = (uint32_t)(esp_timer_get_time() - t0);
    if (ret == ESP_ERR_TIMEOUT) {
        // The transfer never finished: count it and reset the channel (rmt_disable stops it and drops the queue).
        stats_.tx_timeouts++;
        Esp32HealthMonitor::NoteTimeout(ESP32Health::kSiteLedRmt);
        ESP_LOGW(kTag, "RMT transfer did not finish in %d ms: channel reset", config_.rmt_done_timeout_ms);
    } else if (ret != ESP_OK) {
        stats_.tx_errors++;
    } else {
        stats_.frames_sent++;
        if (us > stats_.max_frame_us) stats_.max_frame_us = us;
        if (us > kSlowFrameUs) stats_.slow_frames++;
    }
    if (RMT.int_raw.val & (kRmtTxErrBits | kRmtDmaFailBit)) stats_.rmt_err_flags++;
    if (gdma_ch >= 0 && (GDMA.channel[gdma_ch].out.int_raw.val & kGdmaOutDscrErrBit)) stats_.dma_dscr_errs++;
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

    // Send only what changed (t-0553): a new colour at once, a brightness step (ambient light) at most every
    // brightness_min_interval_ms, and the same frame again every keepalive_ms.
    uint8_t shades[sizeof(sent_shades_)];
    for (int i = 0; i < n_btn; i++) shades[i] = (uint8_t)buttons[i];
    for (int i = 0; i < config_.port_status_count; i++) shades[n_btn + i] = (uint8_t)ports[i];
    const int64_t now_us = esp_timer_get_time();
    const int64_t since_ms = (now_us - last_sent_us_) / 1000;
    const bool shades_changed = !have_sent_ || std::memcmp(shades, sent_shades_, num_leds_) != 0;
    const bool pixels_changed = std::memcmp(pixels_, sent_, num_leds_ * 3) != 0;
    const bool send = send_every_frame_ || shades_changed ||
                      (pixels_changed && since_ms >= (int64_t)config_.brightness_min_interval_ms) ||
                      since_ms >= (int64_t)config_.keepalive_ms;
    if (!send) {
        stats_.frames_skipped++;
        return;
    }
    Refresh();
    std::memcpy(sent_shades_, shades, num_leds_);
    std::memcpy(sent_, pixels_, num_leds_ * 3);
    have_sent_ = true;
    last_sent_us_ = now_us;
}
