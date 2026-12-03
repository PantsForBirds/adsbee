#include "Display_EPD_W21_spi.hh"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "esp32_health_monitor.hh"  // bounded waits (t-0532)
#include "esp_log.h"
#include "esp_timer.h"
#include "winglet_spi_bus.hh"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* kTag = "EPD";

// Vendor custom partial-refresh waveform for ~0.3 s differential updates (the
// "WS6[]" array from the GDEY027T91 P-LUT reference, "//part 0.3s"). Pure
// differential: only LUT1/LUT2 (changed pixels) drive; LUT0/LUT3 (unchanged) are
// zero. See SSD1680_LUT_FORMAT.md for the 159-byte layout and field meanings.
static const uint8_t kPartialLut[159] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x88, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x44, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x0c, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x26, 0x22, 0x22, 0x22, 0x22, 0x22, 0x00, 0x00, 0x00,
    0x06, 0x17, 0x41, 0xa8, 0x32, 0x00,
};

// Reinforcing variant of kPartialLut: also re-drives UNCHANGED pixels each
// refresh (like the OTP partial mode) to keep solids crisp and fight ghosting.
// Differs from kPartialLut only in LUT0 (off 0) and LUT3 (off 36) — the
// unchanged-black / unchanged-white groups, zero in kPartialLut — now driven in
// their settle direction. Polarity is panel-confirmed (0x44 ends black, 0x88
// ends white; see SSD1680_LUT_FORMAT.md §2): LUT0=0x44 (black), LUT3=0x88 (white).
static const uint8_t kPartialLutReinforce[159] = {
    0x44, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x88, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x44, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x88, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x0c, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x26, 0x22, 0x22, 0x22, 0x22, 0x22, 0x00, 0x00, 0x00,
    0x06, 0x17, 0x41, 0xa8, 0x32, 0x00,
};

// ~5 Hz variant of kPartialLutReinforce: same VS groups, but Group0 TP[A] cut
// 12->4 and Group1 dropped (~14 -> ~5 drive frames) to shorten the waveform.
// Reducing frame count is the linear, predictable lever (see SSD1680_LUT_FORMAT.md
// §2c/§2e). Tradeoff: weaker reinforcement -> ghosting accumulates sooner; pair
// continuous use with a periodic full Display(). If a ghost trail shows, raise
// the Group0 TP[A] byte (offset 60) toward 0x05/0x06 (each +1 ~= +27 ms/frame).
static const uint8_t kPartialLutFast5Hz[159] = {
    0x44, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // LUT0
    0x88, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // LUT1
    0x44, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // LUT2
    0x88, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // LUT3
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // LUT4/VCOM
    0x04, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,  // Group0: TP[A]=4 (was 12), TP[C]=1
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // Group1: TP[A]=0 (was 1) -> dropped
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x26, 0x22, 0x22, 0x22, 0x22, 0x22, 0x00, 0x00, 0x00,  // FR/XON (unchanged)
    0x06, 0x17, 0x41, 0xa8, 0x32, 0x00,                    // voltages (unchanged)
};

// ---------------------------------------------------------------------------
// Constructor / Destructor
// ---------------------------------------------------------------------------

DisplayEpdW21::DisplayEpdW21(const Config& config)
    : config_(config), spi_handle_(nullptr), owned_spi_bus_(false) {}

DisplayEpdW21::~DisplayEpdW21() {
  if (spi_handle_ != nullptr) {
    Deinit();
  }
}

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------

bool DisplayEpdW21::Init(bool init_spi_bus) {
  if (spi_handle_ != nullptr) {
    ESP_LOGW(kTag, "Already initialized — call Deinit() first");
    return false;
  }
  // Allocate the drawing canvas (panel-sized framebuffer) on first Init().
  if (!canvas_.has_value()) {
    // In PSRAM, like every Winglet buffer; spi_master copies it to a DMA buffer for each frame it sends.
    canvas_.emplace(kWidth, kHeight, config_.canvas_rotate, config_.canvas_fill, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  }
  if (!canvas_->ok()) {
    ESP_LOGE(kTag, "Canvas framebuffer allocation failed");
    return false;
  }
  // Frame history for the partial old image (t-0543): the last pushed frame and the one before it, in PSRAM.
  if (!plan_.has_history()) {
    const size_t len = canvas_->byte_size();
    uint8_t* a = static_cast<uint8_t*>(heap_caps_malloc(len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    uint8_t* b = static_cast<uint8_t*>(heap_caps_malloc(len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (a == nullptr || b == nullptr) {
      ESP_LOGE(kTag, "Frame history allocation failed: partials write the new image only (no explicit old image)");
      heap_caps_free(a);
      heap_caps_free(b);
      a = b = nullptr;
    }
    plan_.Attach(a, b, len);
  }

  if (init_spi_bus) {
    spi_bus_config_t bus_cfg = {};
    bus_cfg.mosi_io_num     = config_.mosi_pin;
    bus_cfg.miso_io_num     = config_.miso_pin;
    bus_cfg.sclk_io_num     = config_.clk_pin;
    bus_cfg.quadwp_io_num   = -1;
    bus_cfg.quadhd_io_num   = -1;
    bus_cfg.max_transfer_sz = config_.max_transfer_sz;
    esp_err_t ret = spi_bus_initialize(config_.spi_host, &bus_cfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
      ESP_LOGE(kTag, "Failed to initialize SPI bus: %s", esp_err_to_name(ret));
      return false;
    }
    owned_spi_bus_ = true;
    ESP_LOGI(kTag, "Initialized SPI bus on host %d", config_.spi_host);
  }

  // Configure CS and DC as outputs.
  gpio_config_t out_cfg = {};
  out_cfg.mode          = GPIO_MODE_OUTPUT;
  out_cfg.pin_bit_mask  = (1ULL << config_.cs_pin) | (1ULL << config_.dc_pin);
  out_cfg.pull_up_en    = GPIO_PULLUP_DISABLE;
  out_cfg.pull_down_en  = GPIO_PULLDOWN_DISABLE;
  out_cfg.intr_type     = GPIO_INTR_DISABLE;
  esp_err_t ret = gpio_config(&out_cfg);
  if (ret != ESP_OK) {
    ESP_LOGE(kTag, "Failed to configure CS/DC pins: %s", esp_err_to_name(ret));
    if (owned_spi_bus_) { spi_bus_free(config_.spi_host); owned_spi_bus_ = false; }
    return false;
  }
  gpio_set_level(config_.cs_pin, 1);
  gpio_set_level(config_.dc_pin, 1);

  // CS is driven manually so the SPI driver doesn't manage it (spics_io_num = -1).
  spi_device_interface_config_t dev_cfg = {};
  dev_cfg.clock_speed_hz = config_.spi_clock_hz;
  dev_cfg.mode           = 0;   // SSD1680A: CPOL=0, CPHA=0
  dev_cfg.spics_io_num   = -1;
  dev_cfg.queue_size     = 1;
  ret = spi_bus_add_device(config_.spi_host, &dev_cfg, &spi_handle_);
  if (ret != ESP_OK) {
    ESP_LOGE(kTag, "Failed to add SPI device: %s", esp_err_to_name(ret));
    spi_handle_ = nullptr;
    if (owned_spi_bus_) { spi_bus_free(config_.spi_host); owned_spi_bus_ = false; }
    return false;
  }

  // Configure RST and BUSY on the GPIO expander.
  Fxl6408::ConfigurePin(config_.rst_pin,
      { Fxl6408::Direction::kOutput, Fxl6408::PullMode::kNone, true, false });
  Fxl6408::ConfigurePin(config_.busy_pin,
      { Fxl6408::Direction::kInput,  Fxl6408::PullMode::kNone, false, false });

  ApplyHwInit();

  // Configure the LED front light (PWM). Non-fatal if it fails — the display
  // still works without it.
  InitFrontLight();

  ESP_LOGI(kTag, "Initialized (CS:%d DC:%d)", config_.cs_pin, config_.dc_pin);
  return true;
}

bool DisplayEpdW21::Deinit() {
  if (spi_handle_ == nullptr) {
    return true;
  }

  bool ok = true;

  // Turn off the front light and release the LEDC channel.
  if (front_light_ready_) {
    // Idle level that turns the light off (Rev B: dimmest; it can't be turned off).
    ledc_stop(kFrontLightSpeedMode, kFrontLightChannel, config_.front_light_inverted ? 1 : 0);
    front_light_ready_ = false;
  }

  esp_err_t ret = spi_bus_remove_device(spi_handle_);
  if (ret != ESP_OK) {
    ESP_LOGE(kTag, "Failed to remove SPI device: %s", esp_err_to_name(ret));
    ok = false;
  }
  spi_handle_ = nullptr;

  if (owned_spi_bus_) {
    ret = spi_bus_free(config_.spi_host);
    if (ret != ESP_OK) {
      ESP_LOGE(kTag, "Failed to free SPI bus: %s", esp_err_to_name(ret));
      ok = false;
    }
    owned_spi_bus_ = false;
  }

  ESP_LOGI(kTag, "Deinitialized");
  return ok;
}

// ---------------------------------------------------------------------------
// Display control
// ---------------------------------------------------------------------------

bool DisplayEpdW21::IsBusy() {
  bool busy = false;
  if (!Fxl6408::ReadPin(config_.busy_pin, &busy)) {
    // Fail safe: if we can't read BUSY, assume busy so the caller won't write
    // into an in-progress refresh.
    return true;
  }
  if (refresh_pending_) {
    const int64_t now = esp_timer_get_time();
    if (last_busy_poll_us_ != 0) timing_.poll_gap.Add((uint32_t)(now - last_busy_poll_us_));
    last_busy_poll_us_ = now;
    if (!busy) NoteIdle(now);
  }
  return busy;
}

void DisplayEpdW21::NoteActivation(RefreshClass cls, int64_t push_start_us, uint8_t ctrl, uint8_t flags) {
  const int64_t now = esp_timer_get_time();
  PushRecord& r = push_log_[push_log_n_ % kPushLogLen];
  r = PushRecord{};
  r.t_ms  = (uint32_t)(now / 1000);
  r.cls   = (uint8_t)cls;
  r.ctrl  = ctrl;
  r.flags = flags | next_flags_;
  next_flags_ = 0;
  push_log_n_++;
  timing_.push[(int)cls].Add((uint32_t)(now - push_start_us));
  pending_class_     = cls;
  refresh_pending_   = true;
  activation_us_     = now;
  last_busy_poll_us_ = 0;
}

void DisplayEpdW21::NoteIdle(int64_t now_us) {
  if (!refresh_pending_) return;
  timing_.busy[(int)pending_class_].Add((uint32_t)(now_us - activation_us_));
  if (push_log_n_ > 0) {
    PushRecord& r = push_log_[(push_log_n_ - 1) % kPushLogLen];
    if (r.busy_ms == 0) r.busy_ms = (uint32_t)((now_us - activation_us_ + 500) / 1000);
    if (r.flags & 32) abort_stats_.after.Add((uint32_t)(now_us - activation_us_));
  }
  refresh_pending_ = false;
}

void DisplayEpdW21::Display(uint8_t* image) {
  // Full-screen refresh using the fast (temperature-forced) waveform. This
  // flashes/inverts the whole panel and fully clears ghosting — use it to
  // (re)baseline. For continuous no-flash motion use DisplayFast() (partial).
  if (!fast_ready_) {
    InitFast();
  }

  const int64_t  start  = esp_timer_get_time();
  const uint32_t width  = (kWidth % 8 == 0) ? (kWidth / 8) : (kWidth / 8 + 1);
  const uint32_t length = width * kHeight;

  // Hold the bus exclusive while clocking the framebuffer + update trigger so
  // the IMU reader task cannot break the EPD's manual-CS framing.
  AcquireBus();

  WriteCommand(0x4E);
  WriteData(0x00);
  WriteCommand(0x4F);
  WriteData(0x00);
  WriteData(0x00);

  // Stream the whole framebuffer in one transaction. The SSD1680 keeps CS# low
  // across the command + all RAM bytes (datasheet Fig 6-1), so after the 0x24
  // Write-RAM command we hold CS low, set DC high, and burst all pixels at once.
  // The buffer is expected to already be in panel send-order (orientation is set
  // via the GUI rotate/mirror config), so no per-byte reordering happens here.
  WriteCommand(0x24);
  gpio_set_level(config_.cs_pin, 0);
  gpio_set_level(config_.dc_pin, 1);
  SpiWriteBuffer(image, length);
  gpio_set_level(config_.cs_pin, 1);

  TriggerFastUpdate();
  NoteActivation(RefreshClass::kOther, start, 0xC4);

  // Release and return without waiting; the caller polls IsBusy(). A full
  // refresh disturbs the partial baseline, so the next DisplayFast() must
  // re-stage its base image and ping-pong reference.
  ReleaseBus();
  plan_.Invalidate();
  faster_ready_    = false;
  reuse_ok_        = false;
  tuned_lut_ready_ = false;
}

void DisplayEpdW21::DisplayBlocking(uint8_t* image) {
  Display(image);
  WaitBusy();
}

void DisplayEpdW21::Update() {
  reuse_ok_        = false;
  tuned_lut_ready_ = false;
  AcquireBus();
  TriggerUpdate();
  ReleaseBus();
}

void DisplayEpdW21::WhiteScreen() {
  AcquireBus();
  WriteCommand(0x24);
  for (int i = 0; i < kHeight; i++) {
    for (int j = 0; j < kWidth / 8; j++) {
      WriteData(0xFF);
    }
  }
  TriggerUpdate();  // full refresh for a clean white baseline.
  ReleaseBus();
  plan_.Invalidate();
  faster_ready_    = false;
  reuse_ok_        = false;
  tuned_lut_ready_ = false;
}

void DisplayEpdW21::PowerDown() {
  // The Trigger* updates leave the analog booster + oscillator powered on (mode
  // byte bits 1/0 cleared) so back-to-back refreshes skip the soft-start ramp.
  // This turns them back off without driving the panel: 0x22=0x83 = enable clock
  // + disable analog + disable OSC. Call it when continuous fast updates stop so
  // the panel isn't left drawing booster current. Lighter than DeepSleep().
  reuse_ok_ = false;  // analog off: the next partial must enable it again
  AcquireBus();
  WriteCommand(0x22);
  WriteData(0x83);
  WriteCommand(0x20);
  ReleaseBus();
  WaitBusy();
}

void DisplayEpdW21::DeepSleep() {
  reuse_ok_        = false;
  tuned_lut_ready_ = false;
  AcquireBus();
  WriteCommand(0x10);
  WriteData(0x01);
  ReleaseBus();
  vTaskDelay(pdMS_TO_TICKS(100));
}

void DisplayEpdW21::HwReset() {
  reuse_ok_        = false;  // the reset clears the LUT register and powers analog down
  tuned_lut_ready_ = false;
  Fxl6408::WritePin(config_.rst_pin, false);
  vTaskDelay(pdMS_TO_TICKS(10));
  Fxl6408::WritePin(config_.rst_pin, true);
  vTaskDelay(pdMS_TO_TICKS(10));
}

bool DisplayEpdW21::WaitBusy() {
  // After a timeout, don't wait again until Recover(): one stuck panel costs
  // one kBusyTimeoutMs, not one per remaining step of the sequence.
  if (needs_recovery_) return false;
  // 5 ms polls: each is an FXL6408 I2C read; faster polling only adds bus load (and I2C-timeout exposure, b9a3c8c0)
  // to the blocking init/staging paths, which are rare. The refresh loop polls with IsBusy() instead.
  bool busy = false;
  const int64_t deadline_us = esp_timer_get_time() + static_cast<int64_t>(kBusyTimeoutMs) * 1000;
  while (Fxl6408::ReadPin(config_.busy_pin, &busy) && busy) {
    if (esp_timer_get_time() > deadline_us) {
      Esp32HealthMonitor::NoteTimeout(ESP32Health::kSiteEpdBusy);
      needs_recovery_ = true;
      ESP_LOGE("DisplayEpdW21", "BUSY still high after %lu ms: panel needs recovery",
               (unsigned long)kBusyTimeoutMs);
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  NoteIdle(esp_timer_get_time());
  return true;
}

void DisplayEpdW21::Recover() {
  abort_stats_.recoveries++;
  // Forget the staged waveform / partial base: the next push re-stages them
  // with a full refresh. InitFast() pulses RST (clearing a wedged controller)
  // and reloads the fast LUT; its waits are bounded.
  fast_ready_ = faster_ready_ = false;
  plan_.Invalidate();
  needs_recovery_ = false;
  InitFast();
}

// ---------------------------------------------------------------------------
// LED front light (PWM via LEDC)
// ---------------------------------------------------------------------------

bool DisplayEpdW21::InitFrontLight() {
  ledc_timer_config_t timer_cfg = {};
  timer_cfg.speed_mode      = kFrontLightSpeedMode;
  timer_cfg.duty_resolution = kFrontLightResolution;
  timer_cfg.timer_num       = kFrontLightTimer;
  timer_cfg.freq_hz         = config_.front_light_pwm_hz;
  timer_cfg.clk_cfg         = LEDC_AUTO_CLK;
  esp_err_t ret = ledc_timer_config(&timer_cfg);
  if (ret != ESP_OK) {
    ESP_LOGE(kTag, "Front light LEDC timer config failed: %s", esp_err_to_name(ret));
    return false;
  }

  ledc_channel_config_t ch_cfg = {};
  ch_cfg.gpio_num   = config_.front_light_pin;
  ch_cfg.speed_mode = kFrontLightSpeedMode;
  ch_cfg.channel    = kFrontLightChannel;
  ch_cfg.timer_sel  = kFrontLightTimer;
  ch_cfg.duty       = config_.front_light_inverted ? kFrontLightMaxDuty : 0;  // Start dark (or dimmest).
  ch_cfg.hpoint     = 0;
  ret = ledc_channel_config(&ch_cfg);
  if (ret != ESP_OK) {
    ESP_LOGE(kTag, "Front light LEDC channel config failed: %s", esp_err_to_name(ret));
    return false;
  }

  front_light_ready_ = true;
  ESP_LOGI(kTag, "Front light ready (GPIO:%d %dHz)", config_.front_light_pin,
           config_.front_light_pwm_hz);
  return true;
}

void DisplayEpdW21::SetFrontLight(float level) {
  if (!front_light_ready_) {
    ESP_LOGW(kTag, "SetFrontLight before front light init");
    return;
  }
  level = std::clamp(level, 0.0f, 1.0f);
  const float duty_fraction = config_.front_light_inverted ? 1.0f - level : level;
  uint32_t duty = static_cast<uint32_t>(lroundf(duty_fraction * kFrontLightMaxDuty));

  esp_err_t ret = ledc_set_duty(kFrontLightSpeedMode, kFrontLightChannel, duty);
  if (ret == ESP_OK) {
    ret = ledc_update_duty(kFrontLightSpeedMode, kFrontLightChannel);
  }
  if (ret != ESP_OK) {
    ESP_LOGW(kTag, "SetFrontLight failed: %s", esp_err_to_name(ret));
  }
}

void DisplayEpdW21::SetFrontLightForAmbient(float ambient_level) {
  ambient_level = std::clamp(ambient_level, 0.0f, 1.0f);

  // Hump curve: dim in darkness (eye comfort), rise to a peak at mid ambient,
  // then ramp back to 0 once the room lights the panel.
  const float peak_level = config_.front_light_peak_level;
  const float off_level  = config_.front_light_off_level;
  const float dark       = config_.front_light_dark_bright;
  const float peak       = config_.front_light_peak_bright;

  float front;
  if (ambient_level <= peak_level) {
    float t = std::clamp(ambient_level / peak_level, 0.0f, 1.0f);
    front = dark + (peak - dark) * t;
  } else if (ambient_level < off_level) {
    float t = (ambient_level - peak_level) / (off_level - peak_level);
    front = peak * (1.0f - t);
  } else {
    front = 0.0f;
  }
  SetFrontLight(front);
}

void DisplayEpdW21::WriteCommand(uint8_t cmd) {
  gpio_set_level(config_.cs_pin, 0);
  gpio_set_level(config_.dc_pin, 0);
  SpiWrite(cmd);
  gpio_set_level(config_.cs_pin, 1);
}

void DisplayEpdW21::WriteData(uint8_t data) {
  gpio_set_level(config_.cs_pin, 0);
  gpio_set_level(config_.dc_pin, 1);
  SpiWrite(data);
  gpio_set_level(config_.cs_pin, 1);
}

// ---------------------------------------------------------------------------
// Private helpers
// ---------------------------------------------------------------------------

void DisplayEpdW21::ApplyHwInit() {
  HwReset();
  WaitBusy();

  AcquireBus();
  WriteCommand(0x12);  // SWRESET
  ReleaseBus();
  WaitBusy();

  AcquireBus();
  // Driver Output Control: MUX=263 (264 gate lines), GD=0, SM=0, TB=0.
  WriteCommand(0x01);
  WriteData(0x07);  // MUX[7:0] = 263 & 0xFF
  WriteData(0x01);  // MUX[8]   = 263 >> 8
  WriteData(0x00);  // GD=0, SM=0, TB=0

  // Data Entry Mode: Y-increment, X-increment, address update in X direction.
  WriteCommand(0x11);
  WriteData(0x03);

  // RAM X address window: 0x00 to 0x15 (covers 176 source pins).
  WriteCommand(0x44);
  WriteData(0x00);
  WriteData(0x15);

  // RAM Y address window: 0x0000 to 0x0107 (covers 264 gate lines).
  WriteCommand(0x45);
  WriteData(0x00);
  WriteData(0x00);
  WriteData(0x07);
  WriteData(0x01);

  // RAM address counters to (0, 0).
  WriteCommand(0x4E);
  WriteData(0x00);
  WriteCommand(0x4F);
  WriteData(0x00);
  WriteData(0x00);

  ReleaseBus();
  WaitBusy();
}

// The 0x22 "Display Update Control 2" byte is a stage bitfield (see
// SSD1680_LUT_FORMAT.md §5). We clear bits 1+0 (& ~0x03) so the update leaves the
// analog booster + OSC powered ON, letting the next rapid refresh skip the ~90 ms
// soft-start ramp; PowerDown()/DeepSleep() turns them back off when updates stop.

void DisplayEpdW21::TriggerUpdate() {
  WriteCommand(0x22);
  WriteData(0xF4);  // 0xF7 & ~0x03: full refresh, leave booster/OSC on.
  WriteCommand(0x20);
}

void DisplayEpdW21::TriggerFastUpdate() {
  WriteCommand(0x22);
  WriteData(0xC4);  // 0xC7 & ~0x03: Display Mode 1 (cached fast LUT), leave booster/OSC on.
  WriteCommand(0x20);
}

void DisplayEpdW21::TriggerPartialUpdate() {
  WriteCommand(0x22);
  // 0xFC already has bits 1+0 clear, so it already leaves the booster/OSC on.
  WriteData(0xFC);  // Vendor engineer recommendation to get faster partial refresh
  WriteCommand(0x20);
}

void DisplayEpdW21::TriggerFasterUpdate() {
  // Activate using the register-loaded custom waveform LUT (no temp/OTP reload).
  // Vendor EPD_Part_Update_LUT uses 0xCF; we use 0xCC (= 0xCF & ~0x03) to leave
  // the booster/OSC on between frames for faster back-to-back partial updates.
  WriteCommand(0x22);
  WriteData(0xCC);
  WriteCommand(0x20);
}

void DisplayEpdW21::WriteRamFull(uint8_t ram_cmd, const uint8_t* image) {
  // Set RAM address counter to (0,0) then burst the whole framebuffer in one
  // SPI transaction into the given RAM bank (0x24 = BW, 0x26 = "old"/red).
  const uint32_t width  = (kWidth % 8 == 0) ? (kWidth / 8) : (kWidth / 8 + 1);
  const uint32_t length = width * kHeight;

  WriteCommand(0x4E);
  WriteData(0x00);
  WriteCommand(0x4F);
  WriteData(0x00);
  WriteData(0x00);

  WriteCommand(ram_cmd);
  gpio_set_level(config_.cs_pin, 0);
  gpio_set_level(config_.dc_pin, 1);
  SpiWriteBuffer(image, length);
  gpio_set_level(config_.cs_pin, 1);
}

bool DisplayEpdW21::InitFast() {
  // Vendor EPD_HW_Init_Fast: load the fast (differential) waveform by forcing a
  // high temperature so the OTP search selects the fast LUT. The busy-waits here
  // are short LUT-load waits, not a panel refresh.
  HwReset();
  WaitBusy();

  AcquireBus();
  WriteCommand(0x12);  // SWRESET
  ReleaseBus();
  WaitBusy();

  AcquireBus();
  WriteCommand(0x18);  // Temperature sensor select: internal
  WriteData(0x80);

  WriteCommand(0x22);  // Load temperature value
  WriteData(0xB1);
  WriteCommand(0x20);
  ReleaseBus();
  WaitBusy();

  AcquireBus();
  WriteCommand(0x1A);  // Write to temperature register (0x0064 → forces fast WF)
  WriteData(0x64);
  WriteData(0x00);

  WriteCommand(0x22);  // Load LUT with the fast waveform
  WriteData(0x91);
  WriteCommand(0x20);
  ReleaseBus();
  WaitBusy();

  // SWRESET above cleared the gate/entry/window config; restore it so fast
  // frames land identically to full frames (matches ApplyHwInit).
  AcquireBus();
  WriteCommand(0x01);  // Driver Output Control: MUX=263, GD=0, SM=0, TB=0
  WriteData(0x07);
  WriteData(0x01);
  WriteData(0x00);
  WriteCommand(0x11);  // Data Entry Mode: X+/Y+, update X
  WriteData(0x03);
  WriteCommand(0x44);  // RAM X window 0x00..0x15
  WriteData(0x00);
  WriteData(0x15);
  WriteCommand(0x45);  // RAM Y window 0x0000..0x0107
  WriteData(0x00);
  WriteData(0x00);
  WriteData(0x07);
  WriteData(0x01);
  ReleaseBus();

  fast_ready_ = true;
  return true;
}

void DisplayEpdW21::Execute(const epd::Step& step, RefreshClass cls, int64_t start_us) {
  // One push, exactly as epd::RamPlan planned it and epd::EmitStep() orders it (t-0543). Bus held throughout.
  if (!step.push) return;
  struct Sink {
    DisplayEpdW21* d;
    void Cmd(uint8_t c) { d->WriteCommand(c); }
    void Data(uint8_t v) { d->WriteData(v); }
    void Ram(uint8_t bank, const uint8_t* img) { d->WriteRamFull(bank, img); }
  } sink{this};
  AcquireBus();
  epd::EmitStep(step, sink);
  const uint8_t flags = (step.ram26 ? 1 : 0) | (step.temp >= 0 ? 2 : 0) | (step.border >= 0 ? 4 : 0);
  NoteActivation(cls, start_us, step.ctrl, flags);
  ReleaseBus();
  // After a partial that left clock + analog on, its Display Mode 2 LUT is loaded and the rails are up (CC/0C ok).
  reuse_ok_ = !step.full && epd::LeavesAnalogOn(step.ctrl);
  if (step.full) reset_before_partial_ = tuning_.reset_after_full && tuning_.style == epd::Style::kFix;
}

void DisplayEpdW21::ReinitForPartial() {
  // Good Display EPD_Dis_Part / Waveshare EPD_2IN7_V2_Display_Partial pulse RST before a partial. RAM content is
  // kept (FIX writes both banks anyway); registers return to POR, so restore the panel config and the internal
  // temperature sensor (0x18 = 0x80); 0x22 = 0xFC of the partial loads temperature + the Display Mode 2 LUT.
  HwReset();
  WaitBusy();
  AcquireBus();
  WriteCommand(0x12);  // SWRESET
  ReleaseBus();
  WaitBusy();
  AcquireBus();
  WriteCommand(0x18);
  WriteData(0x80);
  WriteCommand(0x01);
  WriteData(0x07);
  WriteData(0x01);
  WriteData(0x00);
  WriteCommand(0x11);
  WriteData(0x03);
  WriteCommand(0x44);
  WriteData(0x00);
  WriteData(0x15);
  WriteCommand(0x45);
  WriteData(0x00);
  WriteData(0x00);
  WriteData(0x07);
  WriteData(0x01);
  ReleaseBus();
  reset_before_partial_ = false;
  next_flags_ |= 8;
}

uint8_t DisplayEpdW21::PartialCtrlByte(RefreshClass cls) const {
  // 0xFC: load temperature + the OTP Display Mode 2 LUT, enable clock + analog, display, leave them on. EXPERIMENTAL
  // tuning may reuse the loaded LUT (0xCC / 0x0C), but only right after another partial that left analog on.
  uint8_t ctrl = 0xFC;
  if (reuse_ok_) ctrl = (cls == RefreshClass::kSettle) ? tuning_.settle_ctrl : tuning_.partial_ctrl;
  return epd::PartialCtrl(ctrl, tuning_.part_poweroff, tuning_.style != epd::Style::kFix);
}

void DisplayEpdW21::PushFollowUp() {
  if (!plan_.clean_pending()) return;
  if (tuning_.lut >= 0 || reinit_pending_ || !plan_.staged()) {
    plan_.Invalidate();
    return;
  }
  Execute(plan_.CleanFinish(PartialCtrlByte(RefreshClass::kFull)), RefreshClass::kFull, esp_timer_get_time());
}

void DisplayEpdW21::PrepareOtpPath() {
  // A style change, or a register-LUT path, may have left 0x37 overwritten: a hardware reset restores the POR /
  // OTP state before the next OTP refresh (InitFast(): RST, SWRESET, temperature + LUT load; bounded waits).
  if (reinit_pending_ || !fast_ready_) {
    reinit_pending_ = false;
    InitFast();
  }
  faster_ready_    = false;
  tuned_lut_ready_ = false;
}

bool DisplayEpdW21::InitPartial(const uint8_t* base, bool wait) {
  // Full (OTP) refresh of `base` that also stages it as the partial base: 0x24 = 0x26 = base (vendor
  // EPD_SetRAMValue_BaseMap), Display Mode 1. 0x37 only in the legacy styles (epd_ram_plan.hh).
  PrepareOtpPath();
  const int64_t start = esp_timer_get_time();
  plan_.set_options(epd::Options{tuning_.full_border, tuning_.part_border});
  cleans_since_deep_ = 0;
  Execute(plan_.Rebase(base, FullCtrlByte(), FullForcedTemp()), RefreshClass::kFull, start);
  if (wait) WaitBusy();
  return true;
}

void DisplayEpdW21::DisplayFast(uint8_t* image, RefreshClass cls) {
  // Partial (Display Mode 2) refresh, no flash, ~0.45 s, non-blocking. STYLE FIX (default): 0x26 = the frame now on
  // the panel, 0x24 = `image`, so exactly the changed pixels get the transition waveforms. The first call (and the
  // first after Display(), Recover() or a style change) is a non-blocking full refresh that stages the base instead.
  if (tuning_.lut >= 0) {
    DisplayTunedLut(image, cls);  // EXPERIMENTAL register-LUT path (t-0531 tuning)
    return;
  }
  if (reinit_pending_ || !plan_.staged()) {
    InitPartial(image, /*wait=*/false);
    return;
  }
  const int64_t start = esp_timer_get_time();
  if (reset_before_partial_) ReinitForPartial();
  plan_.set_options(epd::Options{tuning_.full_border, tuning_.part_border});
  if (abort_restage_) {
    abort_restage_ = false;
    Execute(plan_.PartialAfterAbort(image, PartialCtrlByte(cls), tuning_.abort_base), cls, start);
    return;
  }
  Execute(plan_.Partial(image, PartialCtrlByte(cls)), cls, start);
}

bool DisplayEpdW21::RunningIsMode1Full() const {
  if (!refresh_pending_ || pending_class_ != RefreshClass::kFull || push_log_n_ == 0) return false;
  // Display Mode 2 (partials, the inverse-clean halves) sets 0x22 bit 3; a Display Mode 1 full does not.
  return (push_log_[(push_log_n_ - 1) % kPushLogLen].ctrl & 0x08) == 0;
}

bool DisplayEpdW21::PollBusyLow(int max_ms) {
  bool busy = true;
  for (int i = 0; i <= max_ms; i++) {
    if (Fxl6408::ReadPin(config_.busy_pin, &busy) && !busy) return true;
    if (i < max_ms) vTaskDelay(pdMS_TO_TICKS(1));
  }
  return false;
}

bool DisplayEpdW21::AbortForKey(bool live) {
  // EXPERIMENTAL (t-0560). SSD1680 datasheet (Rev 0.14): BUSY pin "When Busy is High, the operation of the chip should
  // not be interrupted, and command should not be sent" (p.8); 0x20 "User should not interrupt this operation to
  // avoid corruption of panel images" (p.24); 0x12 resets commands and parameters, "RAM are unaffected" (p.23). The
  // datasheet gives no abort command and says nothing of what a reset mid-waveform does to the booster, VCOM or the
  // pixels: that is what this path measures (AbortStats) and what the owner judges by eye.
  const Tuning::AbortMode mode = (tuning_.abort_mode == Tuning::AbortMode::kOff && live && tuning_.att_key_abort &&
                                  pending_class_ == RefreshClass::kPartial)
                                     ? Tuning::AbortMode::kRst
                                     : tuning_.abort_mode;
  if (mode == Tuning::AbortMode::kOff || !refresh_pending_ || reinit_pending_ || !plan_.staged() ||
      tuning_.lut >= 0 || tuning_.style != epd::Style::kFix || needs_recovery_) {
    return false;
  }
  const int64_t t0 = esp_timer_get_time();
  if (RunningIsMode1Full() && !tuning_.abort_full) {
    abort_stats_.skipped_full++;
    return false;
  }
  if (last_abort_us_ != 0 && t0 - last_abort_us_ < (int64_t)tuning_.abort_gap_ms * 1000) {
    abort_stats_.skipped_gap++;
    return false;
  }
  bool busy = false;
  if (!Fxl6408::ReadPin(config_.busy_pin, &busy) || !busy) return false;  // already done: no abort needed
  last_abort_us_ = t0;
  abort_stats_.tried++;
  const RefreshClass cls = pending_class_;
  const uint32_t elapsed_us = (uint32_t)(t0 - activation_us_);
  bool stopped = false;
  if (mode == Tuning::AbortMode::kRst) {
    // Hardware reset: registers to POR (analog + clock off, LUT cleared), RAM kept (FIX rewrites both banks anyway).
    reuse_ok_ = false;
    tuned_lut_ready_ = false;
    Fxl6408::WritePin(config_.rst_pin, false);
    vTaskDelay(pdMS_TO_TICKS(tuning_.abort_rst_low_ms < 1 ? 1 : tuning_.abort_rst_low_ms));
    bool busy_in_reset = true;
    if (Fxl6408::ReadPin(config_.busy_pin, &busy_in_reset) && !busy_in_reset) abort_stats_.busy_low_in_reset++;
    Fxl6408::WritePin(config_.rst_pin, true);
    stopped = PollBusyLow(20);
  } else {
    AcquireBus();
    WriteCommand(0x12);  // SWRESET while BUSY: taken, ignored or queued? BUSY tells.
    ReleaseBus();
    stopped = PollBusyLow(30);
    // If the 0x12 is only queued it resets the registers when the waveform ends: re-init before the next partial.
    reset_before_partial_ = true;
  }
  const uint32_t stop_us = (uint32_t)(esp_timer_get_time() - t0);
  if (!stopped) {
    abort_stats_.not_stopped++;
    ESP_LOGW("DisplayEpdW21", "abort (%s) did not stop the update in %lu us",
             mode == Tuning::AbortMode::kRst ? "RST" : "SWRST", (unsigned long)stop_us);
    return false;  // the update runs on; the caller waits for it as before (BUSY-stuck recovery still applies)
  }
  abort_stats_.stopped++;
  abort_stats_.by_class[(int)cls]++;
  abort_stats_.stop.Add(stop_us);
  abort_stats_.elapsed.Add(elapsed_us);
  const TimingStat& typ = timing_.busy[(int)cls];
  if (typ.n) abort_stats_.remaining.Add(typ.mean_us() > elapsed_us ? typ.mean_us() - elapsed_us : 0);
  // Close the aborted push in the log (busy = how long it ran, flag 16 = aborted); not counted in the BUSY stats.
  if (push_log_n_ > 0) {
    PushRecord& r = push_log_[(push_log_n_ - 1) % kPushLogLen];
    r.busy_ms = (uint32_t)((esp_timer_get_time() - activation_us_ + 500) / 1000);
    r.flags |= 16;
  }
  refresh_pending_ = false;
  // Re-init as fast as the controller allows: SWRESET (BUSY high while it runs, 1 ms polls), the panel config and the
  // internal temperature sensor; 0x22 = FC of the key frame then loads temperature + the Display Mode 2 LUT and enables
  // clock + analog itself. Analog stays off until that partial: the booster is never left on by the abort.
  AcquireBus();
  WriteCommand(0x12);
  ReleaseBus();
  if (!PollBusyLow(20)) {
    needs_recovery_ = true;  // the recovery path (full re-init + full refresh) takes over
    return false;
  }
  AcquireBus();
  WriteCommand(0x18);
  WriteData(0x80);
  WriteCommand(0x01);
  WriteData(0x07);
  WriteData(0x01);
  WriteData(0x00);
  WriteCommand(0x11);
  WriteData(0x03);
  WriteCommand(0x44);
  WriteData(0x00);
  WriteData(0x15);
  WriteCommand(0x45);
  WriteData(0x00);
  WriteData(0x00);
  WriteData(0x07);
  WriteData(0x01);
  ReleaseBus();
  reuse_ok_ = false;
  reset_before_partial_ = false;
  abort_restage_ = true;
  next_flags_ |= 32;  // the next push follows an abort
  abort_stats_.reinit.Add((uint32_t)(esp_timer_get_time() - t0));
  return true;
}

bool DisplayEpdW21::DisplaySettle() {
  if (tuning_.lut >= 0) {
    DisplayTunedLut(canvas_->data(), RefreshClass::kSettle);
    return true;
  }
  if (reinit_pending_ || !plan_.staged()) return false;
  const epd::Step step = plan_.Settle(canvas_->data(), PartialCtrlByte(RefreshClass::kSettle), tuning_.settle_kind);
  if (!step.push) return false;
  if (reset_before_partial_) ReinitForPartial();
  Execute(step, RefreshClass::kSettle, esp_timer_get_time());
  return true;
}

void DisplayEpdW21::DisplayFastRebase(uint8_t* image) {
  if (tuning_.lut >= 0) {
    RebaseTunedLut(image);  // EXPERIMENTAL register-LUT path (t-0531 tuning)
    return;
  }
  const bool deep_due = epd::DeepFullDue(cleans_since_deep_, tuning_.deep_every);
  if (tuning_.full_mode == Tuning::FullMode::kInverse && tuning_.style == epd::Style::kFix && plan_.staged() &&
      plan_.has_history() && !reinit_pending_ && !deep_due) {
    cleans_since_deep_++;
    // Inverse clean: two OTP partials, the second from PushFollowUp() when the panel is idle again.
    const int64_t start = esp_timer_get_time();
    if (reset_before_partial_) ReinitForPartial();
    plan_.set_options(epd::Options{tuning_.full_border, tuning_.part_border});
    Execute(plan_.CleanStart(image, PartialCtrlByte(RefreshClass::kFull)), RefreshClass::kFull, start);
    return;
  }
  InitPartial(image, /*wait=*/false);  // full refresh + new partial base; caller polls IsBusy()
}

// ---------------------------------------------------------------------------
// EXPERIMENTAL refresh tuning (t-0531). Defaults reproduce the shipped behaviour.
// ---------------------------------------------------------------------------

namespace {
bool ValidCtrl(uint8_t c) { return c == 0xFC || c == 0xCC || c == 0x0C; }
}  // namespace

void DisplayEpdW21::SetTuning(const Tuning& t) {
  Tuning n = t;
  if (!ValidCtrl(n.partial_ctrl)) n.partial_ctrl = 0xFC;
  if (!ValidCtrl(n.settle_ctrl)) n.settle_ctrl = 0xFC;
  if (n.lut > (int)PartialLut::kFast5Hz) n.lut = -1;
  if (n.lut < -1) n.lut = -1;
  if (n.att_lut > (int)PartialLut::kFast5Hz || n.att_lut < -1) n.att_lut = -1;
  if (n.settle_passes > 12) n.settle_passes = 12;
  if ((int)n.style > (int)epd::Style::kOld) n.style = epd::Style::kFix;
  if ((int)n.settle_kind > (int)epd::SettleKind::kHold) n.settle_kind = epd::SettleKind::kRedrive;
  if ((int)n.full_mode > (int)Tuning::FullMode::kInverse) n.full_mode = kDefaultFullMode;
  if (n.full_temp_c < 0 || n.full_temp_c > 127) n.full_temp_c = kDefaultFullTempC;
  if (n.deep_every < 0 || n.deep_every > 100) n.deep_every = kDefaultDeepEvery;
  const bool path_changed = n.lut != tuning_.lut || (n.lut >= 0 && n.lut_frames != tuning_.lut_frames) ||
                            n.style != tuning_.style;
  // A change of the full refresh shows itself at once: the next push is a full with the new settings.
  const bool full_changed = n.full_mode != tuning_.full_mode || n.full_temp_c != tuning_.full_temp_c ||
                            n.full_poweroff != tuning_.full_poweroff || n.full_border != tuning_.full_border;
  if (!n.reset_after_full) reset_before_partial_ = false;
  const bool leaves_lut = tuning_.lut >= 0 && n.lut < 0;
  tuning_ = n;
  plan_.set_style(n.style);
  if (path_changed) {  // the next push re-stages with a full refresh, without blocking the caller
    plan_.Invalidate();
    tuned_lut_ready_ = false;
    reuse_ok_        = false;
    // Back to the OTP path, or to FIX, after 0x37 may have been overwritten: hardware-reset the controller first.
    if (leaves_lut || n.style == epd::Style::kFix) reinit_pending_ = true;
  }
  if (path_changed || full_changed) ForceFull();
}

uint8_t DisplayEpdW21::FullCtrlByte() const {
  // 0xF4: sensed temperature, OTP Display Mode 1 LUT, display. 0xD4: the same without re-sensing, after 0x1A forced
  // the temperature (FullForcedTemp()). Bits 1:0 (FIX + full_poweroff): then disable analog + OSC (0xF7 / 0xD7).
  const bool fast = tuning_.full_mode == Tuning::FullMode::kFast;
  return epd::FullCtrl(fast ? epd::FullKind::kForcedTemp : epd::FullKind::kSensed, tuning_.full_poweroff,
                       tuning_.style != epd::Style::kFix);
}

int DisplayEpdW21::FullForcedTemp() const {
  return tuning_.full_mode == Tuning::FullMode::kFast ? tuning_.full_temp_c : -1;
}

void DisplayEpdW21::RebaseTunedLut(const uint8_t* base) {
  plan_.Invalidate();
  faster_ready_  = false;
  reuse_ok_      = false;
  const int64_t start = esp_timer_get_time();
  AcquireBus();
  // The OTP full refresh runs with the POR display options (Display Mode 1 for every waveform setting, no
  // ping-pong), as after InitFaster()'s SWRESET; UploadTunedLut() sets the register-LUT options afterwards.
  WriteCommand(0x37);
  for (int i = 0; i < 10; i++) WriteData(0x00);
  WriteCommand(0x3C);
  WriteData(0x80);
  WriteRamFull(0x24, base);
  WriteRamFull(0x26, base);
  const uint8_t full_ctrl = FullCtrlByte();
  if (FullForcedTemp() >= 0) {  // fast full: force the temperature first
    WriteCommand(0x1A);
    WriteData((uint8_t)FullForcedTemp());
    WriteData(0x00);
  }
  WriteCommand(0x22);
  WriteData(full_ctrl);  // bit 4: loads the OTP LUT, so the register LUT is uploaded after this refresh
  WriteCommand(0x20);
  NoteActivation(RefreshClass::kFull, start);
  ReleaseBus();
  tuned_lut_ready_   = true;
  tuned_lut_pending_ = true;
}

void DisplayEpdW21::UploadTunedLut() {
  // Bus must be held. Same registers as InitFaster(), from a RAM copy so Tuning::lut_frames can override Group0 TP[A].
  const uint8_t* src = kPartialLut;
  if (tuning_.lut == (int)PartialLut::kReinforce) src = kPartialLutReinforce;
  else if (tuning_.lut == (int)PartialLut::kFast5Hz) src = kPartialLutFast5Hz;
  uint8_t lut[159];
  memcpy(lut, src, sizeof(lut));
  if (tuning_.lut_frames != 0) lut[60] = tuning_.lut_frames;  // Group0 TP[A] (SSD1680_LUT_FORMAT.md 2c)
  WriteCommand(0x32);
  for (int i = 0; i < 153; i++) WriteData(lut[i]);
  WriteCommand(0x3F);
  WriteData(lut[153]);
  WriteCommand(0x03);
  WriteData(lut[154]);
  WriteCommand(0x04);
  WriteData(lut[155]);
  WriteData(lut[156]);
  WriteData(lut[157]);
  WriteCommand(0x2C);
  WriteData(lut[158]);
  WriteCommand(0x37);  // vendor EPD_Part_Update_LUT display options (as InitFaster), F[6] = RAM ping-pong
  WriteData(0x00);
  WriteData(0x40);
  WriteData(0x20);
  WriteData(0x10);
  WriteData(0x00);
  WriteData(0x40);
  WriteData(0x00);
  WriteData(0x00);
  WriteCommand(0x3C);
  WriteData(0x80);
}

void DisplayEpdW21::DisplayTunedLut(uint8_t* image, RefreshClass cls) {
  if (!tuned_lut_ready_) {
    RebaseTunedLut(image);  // non-blocking full re-stage; the caller polls IsBusy()
    return;
  }
  const int64_t start = esp_timer_get_time();
  AcquireBus();
  if (tuned_lut_pending_) {
    UploadTunedLut();
    tuned_lut_pending_ = false;
    reuse_ok_          = false;
  }
  WriteRamFull(0x24, image);
  // Never 0xFC here (it would reload the OTP LUT over the register LUT): 0xCC, or 0x0C right after a partial.
  const uint8_t want = (cls == RefreshClass::kSettle) ? tuning_.settle_ctrl : tuning_.partial_ctrl;
  const uint8_t ctrl = (want == 0x0C && reuse_ok_) ? 0x0C : 0xCC;
  WriteCommand(0x22);
  WriteData(ctrl);
  WriteCommand(0x20);
  NoteActivation(cls, start);
  ReleaseBus();
  reuse_ok_ = true;
}

bool DisplayEpdW21::InitFaster(const uint8_t* base, PartialLut lut) {
  // Stage the vendor custom-LUT partial path (vendor EPD_Part_Update_LUT's
  // register loads, hoisted out of the per-frame path). DisplayFast() sets a
  // conflicting 0x37/ping-pong state, so invalidate it here; the OTP path hardware-resets before its next refresh.
  plan_.Invalidate();
  reinit_pending_  = true;
  reuse_ok_        = false;
  tuned_lut_ready_ = false;

  // Select which custom waveform array to upload.
  const uint8_t* lut_data = kPartialLut;  // kPlain (pure differential)
  if (lut == PartialLut::kReinforce)    lut_data = kPartialLutReinforce;
  else if (lut == PartialLut::kFast5Hz) lut_data = kPartialLutFast5Hz;
  active_partial_lut_ = lut;

  HwReset();
  WaitBusy();

  AcquireBus();
  WriteCommand(0x12);  // SWRESET
  ReleaseBus();
  WaitBusy();

  AcquireBus();
  // SWRESET cleared the gate/entry/window config; restore it so frames land
  // identically to full frames and WriteRamFull's addressing matches (mirrors
  // ApplyHwInit / InitFast).
  WriteCommand(0x01);  // Driver Output Control: MUX=263, GD=0, SM=0, TB=0
  WriteData(0x07);
  WriteData(0x01);
  WriteData(0x00);
  WriteCommand(0x11);  // Data Entry Mode: X+/Y+, update X
  WriteData(0x03);
  WriteCommand(0x44);  // RAM X window 0x00..0x15
  WriteData(0x00);
  WriteData(0x15);
  WriteCommand(0x45);  // RAM Y window 0x0000..0x0107
  WriteData(0x00);
  WriteData(0x00);
  WriteData(0x07);
  WriteData(0x01);

  // Stage the base image into both RAM banks and do ONE clean full OTP refresh
  // so the first differential update has a reference and the panel starts from a
  // known state. This MUST happen before the custom LUT is uploaded: the full
  // refresh has bit4 set ("load LUT from OTP"), so running it after the 0x32 LUT
  // load would clobber the custom LUT back to OTP — exactly the bug that made
  // every DisplayFaster() frame a slow flickery full refresh. The custom LUT is
  // purely differential (unchanged pixels get no waveform), so it cannot paint
  // this baseline itself; the OTP full refresh is required here, once.
  WriteRamFull(0x24, base);
  WriteRamFull(0x26, base);
  TriggerUpdate();  // full (OTP) refresh — blocking baseline.
  ReleaseBus();
  WaitBusy();

  // Now upload the custom waveform LUT and its voltage/timing registers once,
  // AFTER the OTP baseline. From here on the panel is only ever activated with
  // 0x22=0xCC (bit4 clear = use the loaded LUT, no OTP reload), so this LUT
  // survives across every subsequent DisplayFaster() frame.
  AcquireBus();
  WriteCommand(0x32);  // Write LUT register (153 bytes)
  for (int i = 0; i < 153; i++) {
    WriteData(lut_data[i]);
  }
  WriteCommand(0x3F);  // EOPT / end option
  WriteData(lut_data[153]);
  WriteCommand(0x03);  // Gate driving voltage (VGH)
  WriteData(lut_data[154]);
  WriteCommand(0x04);  // Source driving voltage (VSH1/VSH2/VSL)
  WriteData(lut_data[155]);
  WriteData(lut_data[156]);
  WriteData(lut_data[157]);
  WriteCommand(0x2C);  // VCOM
  WriteData(lut_data[158]);

  // 0x37 Display Option, vendor EPD_Part_Update_LUT values for the custom-LUT
  // path. Byte F bit6 enables RAM ping-pong as in InitPartial(); bytes B/C/D are
  // the vendor's display-mode bits for this waveform (see SSD1680_LUT_FORMAT.md §4).
  WriteCommand(0x37);
  WriteData(0x00);  // A
  WriteData(0x40);  // B
  WriteData(0x20);  // C
  WriteData(0x10);  // D
  WriteData(0x00);  // E
  WriteData(0x40);  // F: bit6 = RAM ping-pong enable
  WriteData(0x00);  // G
  WriteData(0x00);  // H

  // Lock the border so it does not flash during partial updates.
  WriteCommand(0x3C);
  WriteData(0x80);
  ReleaseBus();

  faster_ready_ = true;
  return true;
}

void DisplayEpdW21::DisplayFaster(uint8_t* image, PartialLut lut) {
  // Partial refresh using the vendor custom ~0.3 s waveform LUT. The first call
  // stages `image` as the base and uploads the LUT (blocking); subsequent calls
  // are non-blocking differential updates against the previous frame.
  //
  // Re-stage when not ready OR when the caller asks for a different LUT than the
  // one currently loaded — the LUT is uploaded only once per init, so switching
  // variants requires re-running InitFaster.
  if (!faster_ready_ || active_partial_lut_ != lut) {
    faster_ready_ = false;
    InitFaster(image, lut);
    return;  // base image is now shown; next call begins differential updates.
  }

  const int64_t start = esp_timer_get_time();
  AcquireBus();
  WriteRamFull(0x24, image);  // new frame into BW RAM
  TriggerFasterUpdate();      // 0x22=0xCC — activate the register-loaded LUT
  NoteActivation(RefreshClass::kPartial, start);
  ReleaseBus();
  // Non-blocking: caller polls IsBusy().
}

void DisplayEpdW21::AcquireBus() {
  bus_ok_ = WingletSpiBus::Lock(WingletSpiBus::kLockTimeoutMs, WingletSpiBus::kEpd);
  if (!bus_ok_) {
    needs_recovery_ = true;  // this sequence's writes are dropped
    return;
  }
  if (spi_handle_ != nullptr) {
    spi_device_acquire_bus(spi_handle_, portMAX_DELAY);  // uncontended: the shared lock is held
  }
}

void DisplayEpdW21::ReleaseBus() {
  if (!bus_ok_) {
    bus_ok_ = true;
    return;
  }
  if (spi_handle_ != nullptr) {
    spi_device_release_bus(spi_handle_);
  }
  WingletSpiBus::Unlock();
}

void DisplayEpdW21::SpiWrite(uint8_t value) {
  if (!bus_ok_) return;  // the bus lock timed out: drop the write (recovery follows)
  spi_transaction_t t = {};
  t.length     = 8;
  t.flags      = SPI_TRANS_USE_TXDATA;
  t.tx_data[0] = value;
  spi_device_polling_transmit(spi_handle_, &t);
}

void DisplayEpdW21::SpiWriteBuffer(const uint8_t* data, size_t len) {
  if (len == 0 || !bus_ok_) return;
  spi_transaction_t t = {};
  t.length    = len * 8;  // length is in bits
  t.tx_buffer = data;
  spi_device_polling_transmit(spi_handle_, &t);
}
