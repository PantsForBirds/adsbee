#pragma once

#include <atomic>
#include <cstdint>
#include "driver/i2s_std.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "winglet_bsp.hh"
#include "peripherals/fxl6408_pin_config.hh"

// Buzzer driver: a square-wave siren on a single GPIO via LEDC PWM.
//
// The tone is a 50%-duty square wave whose frequency is swept up and down to produce a classic
// wailing-siren sound. SetSiren(true/false) requests the siren on or off; Update() (called each main-
// loop iteration) advances the frequency sweep non-blockingly, so nothing here blocks the loop.
//
// Uses its own LEDC timer + channel (from bsp), distinct from the EPD front light's LEDC resources.
//
// Rev B (Drive::kI2sAmplifier): sine wave streamed over I2S to an NS4168 class-D amplifier instead. The
// amplifier draws 13 mA while enabled, so its CTRL pin (on the GPIO expander) is only held high while sound
// is playing. PlayTone() plays a fixed tone (either drive) and takes priority over the siren.
class Buzzer {
 public:
  enum class Drive : uint8_t { kLedcPwm, kI2sAmplifier };

  struct Config {
    Drive          drive        = Drive::kLedcPwm;
    gpio_num_t     pin        = WingletBSP::buzzer_pin;
    ledc_timer_t   ledc_timer   = WingletBSP::buzzer_ledc_timer;
    ledc_channel_t ledc_channel = WingletBSP::buzzer_ledc_channel;
    ledc_mode_t    speed_mode   = LEDC_LOW_SPEED_MODE;
    // 8-bit duty resolution is plenty for a 50% square wave and keeps the max usable frequency high.
    ledc_timer_bit_t duty_resolution = LEDC_TIMER_8_BIT;

    // kI2sAmplifier (Rev B).
    gpio_num_t    i2s_bclk_pin   = WingletBSP::buzzer_i2s_bclk_pin;
    gpio_num_t    i2s_lrclk_pin  = WingletBSP::buzzer_i2s_lrclk_pin;
    gpio_num_t    i2s_dout_pin   = WingletBSP::buzzer_i2s_dout_pin;
    fxl6408_pin_t amp_ctrl_pin   = WingletBSP::buzzer_amp_ctrl_pin;
    uint32_t      sample_rate_hz = 16000;
    // Sine amplitude as a percent of full scale. The HC9650 buzzer is 5.5 ohm, bridged across an amplifier
    // running from VCC, so full scale is well over 1 W.
    uint8_t  volume_pct       = 30;
    uint32_t amp_off_delay_ms = 100;  // Silence before CTRL drops, so the tail of a tone isn't cut.

    // Siren sweep parameters.
    uint32_t freq_min_hz     = 2400;    // sweep low end
    uint32_t freq_max_hz     = 3000;   // sweep high end
    uint32_t sweep_period_ms = 1000;   // full up+down cycle (500 ms each way)
  };

  Buzzer() : Buzzer(Config{}) {}
  explicit Buzzer(const Config& config);
  ~Buzzer();

  Buzzer(const Buzzer&)            = delete;
  Buzzer& operator=(const Buzzer&) = delete;

  // Configures the LEDC timer/channel for this buzzer (silent). Returns false on failure.
  // kI2sAmplifier needs the GPIO expander initialized first.
  bool Init();

  // Silences the buzzer and releases the LEDC channel. Idempotent.
  bool Deinit();

  bool IsInitialized() const { return ready_; }

  // Requests the siren on or off. Cheap; the actual tone is driven by Update().
  void SetSiren(bool on) { siren_on_ = on; }

  // Plays freq_hz for duration_ms (0 = until the next PlayTone()). volume_pct 0 keeps the configured volume;
  // it only applies to kI2sAmplifier.
  void PlayTone(uint32_t freq_hz, uint32_t duration_ms, uint8_t volume_pct = 0);

  // True while the NS4168 CTRL pin is high.
  bool IsAmplifierEnabled() const { return amp_enabled_; }

  Drive drive() const { return config_.drive; }

  // Advances the frequency sweep while the siren is on (self-timed), ends timed tones and switches the
  // amplifier. Call once per main-loop iteration. Returns false on an LEDC error.
  bool Update();

 private:
  // Sets the square-wave output on (50% duty at freq_hz) or off (0% duty).
  bool SetToneHz(uint32_t freq_hz);
  bool SetSilent();

  bool InitI2s();
  // Applies the frequency to the active output; 0 = silent.
  bool Output(uint32_t freq_hz);
  bool SetAmplifierEnabled(bool enabled);
  static void I2sTask(void* arg);

  const Config config_;

  bool     ready_    = false;
  bool     siren_on_ = false;
  bool     tone_active_ = false;   // true while the channel is driving a tone (avoid redundant writes)
  uint32_t output_freq_hz_ = 0;    // Frequency currently applied (LEDC) or requested from the I2S task.

  uint32_t tone_freq_hz_ = 0;      // PlayTone() request, 0 = none.
  int64_t  tone_end_us_  = 0;      // 0 = no end time.

  // Self-timed sweep phase in [0, 1): 0->0.5 ramps freq up, 0.5->1 ramps down.
  float   sweep_phase_    = 0.0f;
  int64_t last_update_us_ = 0;     // 0 = first call
  uint32_t max_duty_      = 0;     // (1 << duty_resolution) - 1, computed at Init()

  // kI2sAmplifier state shared with the I2S task.
  i2s_chan_handle_t     tx_chan_  = nullptr;
  TaskHandle_t          i2s_task_ = nullptr;
  std::atomic<uint32_t> i2s_freq_hz_{0};
  std::atomic<uint8_t>  i2s_volume_pct_{0};
  std::atomic<bool>     i2s_task_exit_{false};
  static constexpr uint32_t kI2sFramesPerWrite = 160;  // 10 ms at 16 kHz.
  // Interleaved stereo; the same sample goes to both slots so either CTRL channel selection plays it.
  int16_t               i2s_frames_[kI2sFramesPerWrite * 2] = {};
  bool                  amp_enabled_     = false;
  int64_t               silent_since_us_ = 0;
};
