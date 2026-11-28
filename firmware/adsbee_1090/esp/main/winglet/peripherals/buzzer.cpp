#include "buzzer.hh"

#include <cmath>

#include "esp_log.h"
#include "esp_timer.h"
#include "peripherals/fxl6408.hh"

static const char* kTag = "Buzzer";

namespace {
constexpr uint32_t kI2sFramesPerWrite = 160;  // 10 ms at 16 kHz.
constexpr float kTwoPi = 6.28318530718f;
}  // namespace

Buzzer::Buzzer(const Config& config) : config_(config) {}

Buzzer::~Buzzer() {
  if (ready_) {
    Deinit();
  }
}

bool Buzzer::Init() {
  if (ready_) {
    ESP_LOGW(kTag, "Already initialized.");
    return false;
  }
  if (config_.drive == Drive::kI2sAmplifier) {
    ready_ = InitI2s();
    return ready_;
  }

  max_duty_ = (1u << config_.duty_resolution) - 1u;

  // Configure the LEDC timer at the low end of the sweep (frequency is changed at runtime).
  ledc_timer_config_t timer_cfg = {};
  timer_cfg.speed_mode      = config_.speed_mode;
  timer_cfg.duty_resolution = config_.duty_resolution;
  timer_cfg.timer_num       = config_.ledc_timer;
  timer_cfg.freq_hz         = config_.freq_min_hz;
  timer_cfg.clk_cfg         = LEDC_AUTO_CLK;
  esp_err_t ret = ledc_timer_config(&timer_cfg);
  if (ret != ESP_OK) {
    ESP_LOGE(kTag, "LEDC timer config failed: %s", esp_err_to_name(ret));
    return false;
  }

  ledc_channel_config_t ch_cfg = {};
  ch_cfg.gpio_num   = config_.pin;
  ch_cfg.speed_mode = config_.speed_mode;
  ch_cfg.channel    = config_.ledc_channel;
  ch_cfg.timer_sel  = config_.ledc_timer;
  ch_cfg.duty       = 0;  // Start silent.
  ch_cfg.hpoint     = 0;
  ret = ledc_channel_config(&ch_cfg);
  if (ret != ESP_OK) {
    ESP_LOGE(kTag, "LEDC channel config failed: %s", esp_err_to_name(ret));
    return false;
  }

  ready_ = true;
  ESP_LOGI(kTag, "Initialized (GPIO%d, timer %d, channel %d).", config_.pin, config_.ledc_timer,
           config_.ledc_channel);
  return true;
}

bool Buzzer::InitI2s() {
  // Amplifier off first: R72 holds CTRL low until the expander drives it.
  if (!Fxl6408::ConfigurePin(config_.amp_ctrl_pin,
                             {Fxl6408::Direction::kOutput, Fxl6408::PullMode::kNone, false, false})) {
    ESP_LOGE(kTag, "Failed to configure amplifier CTRL pin on the GPIO expander.");
    return false;
  }

  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chan_cfg.auto_clear = true;  // Send zeros (silence) when the task stops writing.
  esp_err_t ret = i2s_new_channel(&chan_cfg, &tx_chan_, nullptr);
  if (ret != ESP_OK) {
    ESP_LOGE(kTag, "I2S channel allocation failed: %s", esp_err_to_name(ret));
    tx_chan_ = nullptr;
    return false;
  }

  // NS4168: standard (Philips) I2S, no MCLK.
  i2s_std_config_t std_cfg = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(config_.sample_rate_hz),
      .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
      .gpio_cfg =
          {
              .mclk = I2S_GPIO_UNUSED,
              .bclk = config_.i2s_bclk_pin,
              .ws = config_.i2s_lrclk_pin,
              .dout = config_.i2s_dout_pin,
              .din = I2S_GPIO_UNUSED,
              .invert_flags = {.mclk_inv = false, .bclk_inv = false, .ws_inv = false},
          },
  };
  ret = i2s_channel_init_std_mode(tx_chan_, &std_cfg);
  if (ret == ESP_OK) {
    ret = i2s_channel_enable(tx_chan_);
  }
  if (ret != ESP_OK) {
    ESP_LOGE(kTag, "I2S init failed: %s", esp_err_to_name(ret));
    i2s_del_channel(tx_chan_);
    tx_chan_ = nullptr;
    return false;
  }

  i2s_volume_pct_ = config_.volume_pct;
  if (xTaskCreate(I2sTask, "buzzer_i2s", 3072, this, tskIDLE_PRIORITY + 3, &i2s_task_) != pdPASS) {
    ESP_LOGE(kTag, "Failed to create I2S task.");
    i2s_channel_disable(tx_chan_);
    i2s_del_channel(tx_chan_);
    tx_chan_ = nullptr;
    return false;
  }

  ESP_LOGI(kTag, "Initialized NS4168 I2S drive (BCLK GPIO%d, LRCLK GPIO%d, DOUT GPIO%d, %lu Hz).",
           config_.i2s_bclk_pin, config_.i2s_lrclk_pin, config_.i2s_dout_pin, config_.sample_rate_hz);
  return true;
}

bool Buzzer::Deinit() {
  if (!ready_) {
    return true;
  }
  if (config_.drive == Drive::kLedcPwm) {
    ledc_stop(config_.speed_mode, config_.ledc_channel, 0);
  } else {
    SetAmplifierEnabled(false);
    if (i2s_task_ != nullptr) {
      // Let the task leave i2s_channel_write() on its own; deleting it there would leave the channel locked.
      i2s_freq_hz_   = 0;
      i2s_task_exit_ = true;
      xTaskNotifyGive(i2s_task_);
      while (eTaskGetState(i2s_task_) != eDeleted) {
        vTaskDelay(pdMS_TO_TICKS(10));
      }
      i2s_task_      = nullptr;
      i2s_task_exit_ = false;
    }
    if (tx_chan_ != nullptr) {
      i2s_channel_disable(tx_chan_);
      i2s_del_channel(tx_chan_);
      tx_chan_ = nullptr;
    }
  }
  ready_       = false;
  siren_on_    = false;
  tone_active_ = false;
  tone_freq_hz_   = 0;
  output_freq_hz_ = 0;
  ESP_LOGI(kTag, "Deinitialized.");
  return true;
}

bool Buzzer::SetToneHz(uint32_t freq_hz) {
  if (ledc_set_freq(config_.speed_mode, config_.ledc_timer, freq_hz) != ESP_OK) {
    return false;
  }
  // 50% duty square wave.
  if (ledc_set_duty(config_.speed_mode, config_.ledc_channel, max_duty_ / 2u) != ESP_OK ||
      ledc_update_duty(config_.speed_mode, config_.ledc_channel) != ESP_OK) {
    return false;
  }
  tone_active_ = true;
  return true;
}

bool Buzzer::SetSilent() {
  if (ledc_set_duty(config_.speed_mode, config_.ledc_channel, 0) != ESP_OK ||
      ledc_update_duty(config_.speed_mode, config_.ledc_channel) != ESP_OK) {
    return false;
  }
  tone_active_ = false;
  return true;
}

void Buzzer::PlayTone(uint32_t freq_hz, uint32_t duration_ms, uint8_t volume_pct) {
  tone_freq_hz_   = freq_hz;
  tone_end_us_    = duration_ms == 0 ? 0 : esp_timer_get_time() + static_cast<int64_t>(duration_ms) * 1000;
  i2s_volume_pct_ = volume_pct == 0 ? config_.volume_pct : (volume_pct > 100 ? 100 : volume_pct);
}

bool Buzzer::Update() {
  if (!ready_) {
    return false;
  }

  // Self-timed sweep advance.
  const int64_t now_us = esp_timer_get_time();
  float dt = 0.0f;
  if (last_update_us_ != 0) {
    dt = (now_us - last_update_us_) * 1e-6f;
  }
  last_update_us_ = now_us;

  // A PlayTone() tone takes priority over the siren until it times out.
  if (tone_freq_hz_ != 0 && tone_end_us_ != 0 && now_us >= tone_end_us_) {
    tone_freq_hz_   = 0;
    i2s_volume_pct_ = config_.volume_pct;
  }
  if (tone_freq_hz_ != 0) {
    return Output(tone_freq_hz_);
  }

  if (!siren_on_) {
    // Silence when off; reset the sweep so it starts low next time.
    sweep_phase_ = 0.0f;
    return Output(0);
  }

  const float period_s = config_.sweep_period_ms / 1000.0f;
  if (period_s > 0.0f) {
    sweep_phase_ += dt / period_s;
    while (sweep_phase_ >= 1.0f) sweep_phase_ -= 1.0f;
  }

  // Triangle wave over the sweep: 0..0.5 ramps up, 0.5..1 ramps down.
  float tri = (sweep_phase_ < 0.5f) ? (sweep_phase_ * 2.0f) : (2.0f - sweep_phase_ * 2.0f);
  uint32_t freq_hz =
      config_.freq_min_hz + static_cast<uint32_t>(tri * (config_.freq_max_hz - config_.freq_min_hz));

  return Output(freq_hz);
}

bool Buzzer::Output(uint32_t freq_hz) {
  if (config_.drive == Drive::kLedcPwm) {
    // Only touch the LEDC when the frequency changes.
    if (freq_hz == output_freq_hz_) {
      return true;
    }
    output_freq_hz_ = freq_hz;
    return freq_hz == 0 ? SetSilent() : SetToneHz(freq_hz);
  }

  output_freq_hz_ = freq_hz;
  i2s_freq_hz_    = freq_hz;
  const int64_t now_us = esp_timer_get_time();
  if (freq_hz != 0) {
    silent_since_us_ = 0;
    if (!amp_enabled_) {
      xTaskNotifyGive(i2s_task_);
      return SetAmplifierEnabled(true);
    }
    return true;
  }
  if (amp_enabled_) {
    if (silent_since_us_ == 0) {
      silent_since_us_ = now_us;
    } else if (now_us - silent_since_us_ >= static_cast<int64_t>(config_.amp_off_delay_ms) * 1000) {
      return SetAmplifierEnabled(false);
    }
  }
  return true;
}

bool Buzzer::SetAmplifierEnabled(bool enabled) {
  if (!Fxl6408::WritePin(config_.amp_ctrl_pin, enabled)) {
    ESP_LOGE(kTag, "Failed to %s amplifier CTRL.", enabled ? "set" : "clear");
    return false;
  }
  amp_enabled_ = enabled;
  return true;
}

void Buzzer::I2sTask(void* arg) {
  Buzzer* self = static_cast<Buzzer*>(arg);
  // Interleaved stereo; the same sample goes to both slots so either CTRL channel selection plays it.
  static int16_t frames[kI2sFramesPerWrite * 2];
  float phase = 0.0f;
  while (!self->i2s_task_exit_) {
    uint32_t freq_hz = self->i2s_freq_hz_;
    if (freq_hz == 0) {
      // Idle: DMA auto-clear keeps sending silence. Wake on the next tone, or poll in case one was missed.
      phase = 0.0f;
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
      continue;
    }
    const float amplitude = 32767.0f * self->i2s_volume_pct_ / 100.0f;
    const float step      = kTwoPi * freq_hz / self->config_.sample_rate_hz;
    for (uint32_t i = 0; i < kI2sFramesPerWrite; i++) {
      int16_t sample    = static_cast<int16_t>(amplitude * sinf(phase));
      frames[2 * i]     = sample;
      frames[2 * i + 1] = sample;
      phase += step;
      if (phase >= kTwoPi) phase -= kTwoPi;
    }
    size_t written = 0;
    i2s_channel_write(self->tx_chan_, frames, sizeof(frames), &written, pdMS_TO_TICKS(100));
  }
  vTaskDelete(nullptr);
}
