#include "lsm6dsv.hh"
#include "winglet_spi_bus.hh"  // shared, timed SPI bus lock (t-0532)

#include <algorithm>
#include <cmath>
#include <cstring>
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* kTag = "LSM6DSV";

// SPI frame: bit7 = 1 → read, bit7 = 0 → write.
// LSM6DSV uses SPI Mode 3 (CPOL=1, CPHA=1) per datasheet §7.2.
static constexpr uint8_t kSpiReadFlag  = 0x80;
static constexpr uint8_t kSpiWriteFlag = 0x00;

// ---------------------------------------------------------------------------
// Constructor / Destructor
// ---------------------------------------------------------------------------

Lsm6dsv::Lsm6dsv(const Config& config)
    : config_(config),
      spi_handle_(nullptr),
      reader_task_(nullptr),
      accel_fs_(config.accel_fs),
      gyro_fs_(config.gyro_fs),
      data_() {}

Lsm6dsv::~Lsm6dsv() {
  if (spi_handle_ != nullptr) {
    Deinit();
  }
}

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------

bool Lsm6dsv::Init(bool init_spi_bus) {  // NOLINT: default in header
  if (spi_handle_ != nullptr) {
    ESP_LOGW(kTag, "Already initialized — call Deinit() first");
    return false;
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

  // Add device to the SPI bus.
  // Use hardware CS and SPI Mode 3 (CPOL=1, CPHA=1) matching the PoC.
  spi_device_interface_config_t dev_cfg = {};
  dev_cfg.mode           = 3;
  dev_cfg.clock_speed_hz = config_.spi_clock_hz;
  dev_cfg.spics_io_num   = config_.cs_pin;
  dev_cfg.queue_size     = 1;

  esp_err_t ret = spi_bus_add_device(config_.spi_host, &dev_cfg, &spi_handle_);
  if (ret != ESP_OK) {
    ESP_LOGE(kTag, "Failed to add SPI device: %s", esp_err_to_name(ret));
    spi_handle_ = nullptr;
    return false;
  }

  vTaskDelay(pdMS_TO_TICKS(10));

  // The IMU keeps power across ESP32 resets. If the ESP32 reset while the sensor hub or embedded-function
  // bank was selected, every user-bank access (WHO_AM_I included) would hit the wrong bank, so select the
  // user bank first. FUNC_CFG_ACCESS is reachable from every bank.
  WriteRegister(kRegFuncCfgAccess, 0);

  // Verify device identity.
  uint8_t who_am_i = 0;
  ret = ReadRegister(kRegWhoAmI, &who_am_i);
  if (ret != ESP_OK || who_am_i != kWhoAmIValue) {
    ESP_LOGE(kTag, "WHO_AM_I failed: got 0x%02X, expected 0x%02X",
             who_am_i, kWhoAmIValue);
    Deinit();
    return false;
  }

  // Start from a clean device: the previous session's configuration (sensor hub master, SFLP, page
  // selection) is still running otherwise.
  if (!SoftReset()) {
    ESP_LOGE(kTag, "Reset failed");
    Deinit();
    return false;
  }

  if (!ApplyConfig()) {
    Deinit();
    return false;
  }

  // Spawn the reader task before enabling the ISR so reader_task_ is valid
  // when the first notification arrives.
  xTaskCreate(ReaderTask, "lsm6dsv_reader", config_.reader_task_stack,
              this, config_.reader_task_priority, &reader_task_);
  if (reader_task_ == nullptr) {
    ESP_LOGE(kTag, "Failed to create reader task");
    Deinit();
    return false;
  }

  // Configure INT2 and install ISR last.
  gpio_config_t int2_cfg = {};
  int2_cfg.pin_bit_mask = 1ULL << config_.int2_pin;
  int2_cfg.mode         = GPIO_MODE_INPUT;
  int2_cfg.pull_up_en   = GPIO_PULLUP_DISABLE;
  int2_cfg.pull_down_en = GPIO_PULLDOWN_ENABLE;
  int2_cfg.intr_type    = GPIO_INTR_POSEDGE;
  ret = gpio_config(&int2_cfg);
  if (ret != ESP_OK) {
    ESP_LOGE(kTag, "Failed to configure INT2 pin: %s", esp_err_to_name(ret));
    Deinit();
    return false;
  }

  ret = gpio_isr_handler_add(config_.int2_pin, Int2IsrHandler, this);
  if (ret != ESP_OK) {
    ESP_LOGE(kTag, "Failed to install INT2 ISR: %s", esp_err_to_name(ret));
    Deinit();
    return false;
  }

  ESP_LOGI(kTag, "Initialized. WHO_AM_I=0x%02X", who_am_i);
  return true;
}

bool Lsm6dsv::Deinit() {
  if (spi_handle_ == nullptr) {
    return true;
  }

  gpio_isr_handler_remove(config_.int2_pin);
  gpio_set_intr_type(config_.int2_pin, GPIO_INTR_DISABLE);

  if (reader_task_ != nullptr) {
    vTaskDelete(reader_task_);
    reader_task_ = nullptr;
  }

  bool ok = true;
  esp_err_t ret = spi_bus_remove_device(spi_handle_);
  if (ret != ESP_OK) {
    ESP_LOGE(kTag, "Failed to remove SPI device: %s", esp_err_to_name(ret));
    ok = false;
  }
  spi_handle_ = nullptr;
  ESP_LOGI(kTag, "Deinitialized");
  return ok;
}

// ---------------------------------------------------------------------------
// Sensor control
// ---------------------------------------------------------------------------

bool Lsm6dsv::SoftReset() {
  // The IMU keeps power (and keeps running) across ESP32 resets. If a sensor hub read was running, the hub
  // master is still cycling, and SW_RESET neither stops it nor resets the sensor hub bank: resetting in the
  // middle of an I2C transfer left the hub master dead (no ENDOP, no NACK). So: power the sensors down (the
  // accelerometer is the hub trigger; ST's reset sequence), stop the master and let a transfer in flight
  // finish, then do a global SW_POR, which also resets the sensor hub and embedded-function banks, then the
  // SW_RESET below.
  if (WriteRegister(kRegCtrl1, 0) != ESP_OK || WriteRegister(kRegCtrl2, 0) != ESP_OK) return false;
  esp_err_t ret = WriteRegister(kRegFuncCfgAccess, kShubRegAccess);
  if (ret == ESP_OK) ret = WriteRegister(kShubRegMasterConfig, 0);
  WriteRegister(kRegFuncCfgAccess, 0);
  if (ret != ESP_OK) return false;
  vTaskDelay(pdMS_TO_TICKS(kShubSettleMs));  // Let a transfer in flight finish.
  if (WriteRegister(kRegFuncCfgAccess, kFuncCfgSwPor) != ESP_OK) return false;
  vTaskDelay(pdMS_TO_TICKS(kSwPorTimeMs));

  ret = WriteRegister(kRegCtrl3, kCtrl3SwReset);
  if (ret != ESP_OK) return false;

  const uint32_t kTimeoutMs = 50;
  const uint32_t kPollMs    = 2;
  uint32_t elapsed = 0;
  while (elapsed < kTimeoutMs) {
    vTaskDelay(pdMS_TO_TICKS(kPollMs));
    elapsed += kPollMs;
    uint8_t ctrl3 = 0;
    ret = ReadRegister(kRegCtrl3, &ctrl3);
    if (ret != ESP_OK) return false;
    if (!(ctrl3 & kCtrl3SwReset)) break;
  }
  if (elapsed >= kTimeoutMs) {
    ESP_LOGE(kTag, "Software reset timed out");
    return false;
  }
  ret = WriteRegister(kRegCtrl3, kCtrl3IfInc | kCtrl3Bdu);
  if (ret != ESP_OK) return false;

  data_.quaternion_valid = false;
  return true;
}

bool Lsm6dsv::SetAccelConfig(AccelOdr odr, AccelFs fs, AccelMode mode) {
  // CTRL1 = [0][OP_MODE_XL_2:0][ODR_XL_3:0]; full-scale lives in CTRL8 (FS_XL).
  uint8_t ctrl1 = ((static_cast<uint8_t>(mode) & 0x07) << 4) |
                   (static_cast<uint8_t>(odr) & 0x0F);
  if (WriteRegister(kRegCtrl1, ctrl1) != ESP_OK) return false;

  uint8_t ctrl8 = 0;
  if (ReadRegister(kRegCtrl8, &ctrl8) != ESP_OK) return false;
  ctrl8 = (ctrl8 & ~kCtrl8FsXlMask) | (static_cast<uint8_t>(fs) & kCtrl8FsXlMask);
  if (WriteRegister(kRegCtrl8, ctrl8) != ESP_OK) return false;

  accel_fs_ = fs;
  return true;
}

bool Lsm6dsv::SetGyroConfig(GyroOdr odr, GyroFs fs, GyroMode mode) {
  // CTRL2 = [0][OP_MODE_G_2:0][ODR_G_3:0]; full-scale lives in CTRL6 (FS_G).
  uint8_t ctrl2 = ((static_cast<uint8_t>(mode) & 0x07) << 4) |
                   (static_cast<uint8_t>(odr) & 0x0F);
  if (WriteRegister(kRegCtrl2, ctrl2) != ESP_OK) return false;

  uint8_t ctrl6 = 0;
  if (ReadRegister(kRegCtrl6, &ctrl6) != ESP_OK) return false;
  ctrl6 = (ctrl6 & ~kCtrl6FsGMask) | (static_cast<uint8_t>(fs) & kCtrl6FsGMask);
  if (WriteRegister(kRegCtrl6, ctrl6) != ESP_OK) return false;

  gyro_fs_ = fs;
  return true;
}

bool Lsm6dsv::SetSflpOdr(SflpOdr odr) {
  // SFLP_ODR (0x5E, emb bank): write the game-ODR field while keeping the
  // read-as-1 bits (6,1,0) set, as ModifyEmbRegister only touches the masked bits.
  return ModifyEmbRegister(kRegSflpOdr, kSflpOdrMask | kSflpOdrFixed,
                            static_cast<uint8_t>(odr) | kSflpOdrFixed) == ESP_OK;
}

bool Lsm6dsv::ResetSflp() {
  return ModifyEmbRegister(kRegEmbFuncInitA, kEmbFuncInitASflpGameInit,
                            kEmbFuncInitASflpGameInit) == ESP_OK;
}

bool Lsm6dsv::SetBdu(bool enable) {
  uint8_t ctrl3 = 0;
  if (ReadRegister(kRegCtrl3, &ctrl3) != ESP_OK) return false;
  if (enable) { ctrl3 |= kCtrl3Bdu; } else { ctrl3 &= ~kCtrl3Bdu; }
  return WriteRegister(kRegCtrl3, ctrl3) == ESP_OK;
}

bool Lsm6dsv::SetGyroLpf1Bw(GyroLpf1Bw bw) {
  // LPF1_G_BW_[2:0] occupies CTRL6 bits [6:4]; preserve FS_G in bits [3:0].
  uint8_t ctrl6 = 0;
  if (ReadRegister(kRegCtrl6, &ctrl6) != ESP_OK) return false;
  ctrl6 = (ctrl6 & ~kCtrl6Lpf1BwMask) |
          ((static_cast<uint8_t>(bw) << 4) & kCtrl6Lpf1BwMask);
  return WriteRegister(kRegCtrl6, ctrl6) == ESP_OK;
}

bool Lsm6dsv::SetAccelFilterConfig(bool lpf2_enable, AccelLpf2Odr lpf2_odr,
                                    bool hpf_enable, AccelHpfOdr hpf_odr) {
  // The bandwidth code sits in CTRL8[7:5] (HP_LPF2_XL_BW); whether it is a
  // low-pass (LPF2) or high-pass (slope) filter is selected by the enable bits
  // in CTRL9.  The two ODR enums share the same 3-bit code space (Table 68).
  uint8_t bw_code = hpf_enable ? static_cast<uint8_t>(hpf_odr)
                               : static_cast<uint8_t>(lpf2_odr);

  uint8_t ctrl8 = 0;
  if (ReadRegister(kRegCtrl8, &ctrl8) != ESP_OK) return false;
  ctrl8 = (ctrl8 & ~kCtrl8BwMask) | ((bw_code << 5) & kCtrl8BwMask);
  if (WriteRegister(kRegCtrl8, ctrl8) != ESP_OK) return false;

  uint8_t ctrl9 = 0;
  if (ReadRegister(kRegCtrl9, &ctrl9) != ESP_OK) return false;
  ctrl9 &= ~(kCtrl9Lpf2XlEn | kCtrl9HpSlopeXlEn);
  if (lpf2_enable) ctrl9 |= kCtrl9Lpf2XlEn;
  if (hpf_enable)  ctrl9 |= kCtrl9HpSlopeXlEn;
  return WriteRegister(kRegCtrl9, ctrl9) == ESP_OK;
}

bool Lsm6dsv::SetFifoConfig(FifoMode mode, FifoBdr accel_bdr, FifoBdr gyro_bdr) {
  uint8_t ctrl3 = (static_cast<uint8_t>(gyro_bdr)  << 4) |
                   static_cast<uint8_t>(accel_bdr);
  if (WriteRegister(kRegFifoCtrl3, ctrl3) != ESP_OK) return false;
  uint8_t ctrl4 = 0;
  if (ReadRegister(kRegFifoCtrl4, &ctrl4) != ESP_OK) return false;
  ctrl4 = (ctrl4 & 0xF8) | (static_cast<uint8_t>(mode) & 0x07);
  return WriteRegister(kRegFifoCtrl4, ctrl4) == ESP_OK;
}

bool Lsm6dsv::SetInt1Routing(uint8_t mask) {
  return WriteRegister(kRegMd1Cfg, mask) == ESP_OK;
}

bool Lsm6dsv::SetInt2Routing(uint8_t mask) {
  return WriteRegister(kRegMd2Cfg, mask | kMdCfgIntEmbFunc) == ESP_OK;
}

bool Lsm6dsv::SetI2cDisabled(bool disable) {
  // I2C_I3C_disable is IF_CFG (0x03) bit 0, not a CTRL4 bit.
  uint8_t if_cfg = 0;
  if (ReadRegister(kRegIfCfg, &if_cfg) != ESP_OK) return false;
  if (disable) { if_cfg |= kIfCfgI2cI3cDisable; }
  else         { if_cfg &= ~kIfCfgI2cI3cDisable; }
  return WriteRegister(kRegIfCfg, if_cfg) == ESP_OK;
}

// ---------------------------------------------------------------------------
// Update — reads raw accel/gyro/temp; quaternion updated by reader task
// ---------------------------------------------------------------------------

bool Lsm6dsv::Update() {
  uint8_t raw[14] = {};
  // Hold the bus around the burst so it can't contend with the EPD's frame burst
  // on the shared host; DecodeImu runs after release.
  if (!AcquireBus()) return false;
  esp_err_t ret = ReadRegisters(kRegOutTempL, raw, sizeof(raw));
  ReleaseBus();
  if (ret != ESP_OK) {
    ESP_LOGW(kTag, "IMU burst read failed: %s", esp_err_to_name(ret));
    return false;
  }
  DecodeImu(raw);
  return true;
}

size_t Lsm6dsv::ReadFifo(FifoSample* out, size_t max_samples, bool* overrun) {
  static constexpr uint8_t kStatus2DiffFifo8    = (1 << 0);
  static constexpr uint8_t kStatus2OvrLatched   = (1 << 3);
  static constexpr uint8_t kTagGyro             = 0x01;
  static constexpr uint8_t kTagAccel            = 0x02;
  static constexpr size_t  kWordBytes           = 7;  // TAG + X/Y/Z
  static constexpr size_t  kWordsPerRead        = 4;  // ReadRegisters() bursts up to 31 bytes.

  if (overrun) *overrun = false;
  if (fifo_rate_hz_ <= 0.0f) return 0;
  uint8_t status[2] = {};
  fifo_stats_.reads++;
  if (!AcquireBus()) {
    fifo_stats_.bus_fails++;
    return 0;
  }
  esp_err_t ret = ReadRegisters(kRegFifoStatus1, status, sizeof(status));
  ReleaseBus();
  if (ret != ESP_OK) return 0;
  if (overrun) *overrun = (status[1] & kStatus2OvrLatched) != 0;
  size_t words_left = status[0] | ((status[1] & kStatus2DiffFifo8) ? 0x100 : 0);
  fifo_stats_.level_last = words_left;
  if (words_left > fifo_stats_.level_max) fifo_stats_.level_max = words_left;

  const float asens = AccelSensitivity();
  const float gsens = GyroSensitivity();
  size_t num_samples = 0;
  // Gyro and accel words alternate, so 2 words per sample; stop early rather than leave a sample half read.
  while (words_left > 0 && num_samples < max_samples) {
    const size_t words = std::min({words_left, kWordsPerRead, 2 * (max_samples - num_samples)});
    uint8_t raw[kWordsPerRead * kWordBytes];
    if (!AcquireBus()) {
      fifo_stats_.bus_fails++;
      break;
    }
    // The FIFO output address wraps from FIFO_DATA_OUT_Z_H back to the tag, so one burst reads several words.
    ret = ReadRegisters(kRegFifoDataOutTag, raw, words * kWordBytes);
    ReleaseBus();
    if (ret != ESP_OK) break;
    words_left -= words;
    for (size_t i = 0; i < words; i++) {
      const uint8_t* w = raw + i * kWordBytes;
      const glm::vec3 v(static_cast<int16_t>(w[2] << 8 | w[1]), static_cast<int16_t>(w[4] << 8 | w[3]),
                        static_cast<int16_t>(w[6] << 8 | w[5]));
      const uint8_t tag = w[0] >> 3;
      if (tag == kTagAccel) {
        fifo_last_accel_mg_ = v * asens;
      } else if (tag == kTagGyro && num_samples < max_samples) {
        out[num_samples].gyro_mdps = v * gsens;
        out[num_samples].accel_mg  = fifo_last_accel_mg_;
        num_samples++;
      }
    }
  }
  return num_samples;
}

// ---------------------------------------------------------------------------
// Reader task — runs at elevated priority, woken by INT2 ISR
// ---------------------------------------------------------------------------

void Lsm6dsv::ReaderTask(void* arg) {
  Lsm6dsv* self = static_cast<Lsm6dsv*>(arg);
  uint32_t isr_count = 0;
  while (true) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    isr_count++;
    uint8_t quat_raw[8] = {};
    // Hold the bus across the whole stateful page-read so the EPD (shared host)
    // can't interleave a frame burst mid-sequence and corrupt the bank/page state.
    if (!self->AcquireBus()) continue;  // the bus is stuck: skip this sample
    esp_err_t ret = self->ReadQuaternionFromPage(quat_raw);
    self->ReleaseBus();
    // ESP_LOGI(kTag, "INT2 #%lu page_read=%s raw=%02X%02X %02X%02X %02X%02X %02X%02X",
    //          isr_count, (ret == ESP_OK) ? "ok" : esp_err_to_name(ret),
    //          quat_raw[0], quat_raw[1], quat_raw[2], quat_raw[3],
    //          quat_raw[4], quat_raw[5], quat_raw[6], quat_raw[7]);
    if (ret == ESP_OK) {
      self->DecodeAndNormalizeQuaternion(quat_raw);
    }
  }
}

// ---------------------------------------------------------------------------
// Private helpers
// ---------------------------------------------------------------------------

bool Lsm6dsv::ApplyConfig() {
  esp_err_t ret;

  // Follows the ST FAE PoC sequence, with register semantics corrected against
  // the datasheet (FS in CTRL6/CTRL8, ENDOP routing via INT2_CTRL, etc.).

  // 1. Enable SFLP and set its ODR in the embedded bank.
  if (!ConfigureSflp()) return false;

  // 2. CTRL4 = DRDY_MASK (mask DRDY until the filters have settled).
  ret = WriteRegister(kRegCtrl4, kCtrl4DrdyMask);
  if (ret != ESP_OK) return false;

  // 3. Gyroscope full-scale → CTRL6 (FS_G[3:0]); accel full-scale → CTRL8 (FS_XL).
  ret = WriteRegister(kRegCtrl6, static_cast<uint8_t>(config_.gyro_fs) & kCtrl6FsGMask);
  if (ret != ESP_OK) return false;
  ret = WriteRegister(kRegCtrl8, static_cast<uint8_t>(config_.accel_fs) & kCtrl8FsXlMask);
  if (ret != ESP_OK) return false;

  // 4. EMB_FUNC_CFG (0x63): mask the XL/GY settling interrupts (PoC value 0x30).
  ret = WriteRegister(kRegEmbFuncCfg, 0x30);
  if (ret != ESP_OK) return false;

  // 5. CTRL1 / CTRL2 — operating mode [6:4] + ODR [3:0].
  ret = WriteRegister(kRegCtrl1,
                      ((static_cast<uint8_t>(config_.accel_mode) & 0x07) << 4) |
                       (static_cast<uint8_t>(config_.accel_odr) & 0x0F));
  if (ret != ESP_OK) return false;
  ret = WriteRegister(kRegCtrl2,
                      ((static_cast<uint8_t>(config_.gyro_mode) & 0x07) << 4) |
                       (static_cast<uint8_t>(config_.gyro_odr) & 0x0F));
  if (ret != ESP_OK) return false;

  // 6. Route the SFLP end-of-operation interrupt to INT2 (INT2_CTRL bit 7).
  ret = WriteRegister(kRegInt2Ctrl, kInt2CtrlEmbFuncEndop);
  if (ret != ESP_OK) return false;

  // 7. Accel + gyro FIFO batching for the ESP32 AHRS. The actual rate is the nominal one scaled by the
  // factory INTERNAL_FREQ_FINE trim (0.13 % per LSB, datasheet "ODR accuracy").
  if (config_.fifo_bdr != FifoBdr::kBdrOff) {
    if (!SetFifoConfig(FifoMode::kContinuous, config_.fifo_bdr, config_.fifo_bdr)) return false;
    uint8_t freq_fine = 0;
    if (ReadRegister(kRegInternalFreqFine, &freq_fine) != ESP_OK) return false;
    const uint8_t bdr = static_cast<uint8_t>(config_.fifo_bdr);  // 1 = 1.875 Hz, then 7.5 Hz doubling.
    const float nominal_hz = bdr == 1 ? 1.875f : 7.5f * static_cast<float>(1 << (bdr - 2));
    fifo_rate_hz_ = nominal_hz * (1.0f + 0.0013f * static_cast<int8_t>(freq_fine));
  }

  accel_fs_ = config_.accel_fs;
  gyro_fs_  = config_.gyro_fs;
  return true;
}

bool Lsm6dsv::ConfigureSflp() {
  // Open the embedded bank, enable the SFLP game-rotation-vector function, set
  // its ODR (preserving SFLP_ODR's read-as-1 bits), then close the bank.
  esp_err_t ret = WriteRegister(kRegFuncCfgAccess, kFuncCfgEn);
  if (ret != ESP_OK) return false;

  ret = WriteEmbRegister(kRegEmbFuncEnA, kEmbFuncEnASflp);
  if (ret != ESP_OK) { WriteRegister(kRegFuncCfgAccess, 0); return false; }

  ret = WriteEmbRegister(kRegSflpOdr,
                         static_cast<uint8_t>(config_.sflp_odr) | kSflpOdrFixed);
  if (ret != ESP_OK) { WriteRegister(kRegFuncCfgAccess, 0); return false; }

  return WriteRegister(kRegFuncCfgAccess, 0) == ESP_OK;
}

esp_err_t Lsm6dsv::ReadQuaternionFromPage(uint8_t buf[8]) {
  // Embedded advanced features page read sequence (ST workaround):
  //   0x01 = 0x80  — enter embedded-functions bank (FUNC_CFG_EN)
  //   0x17 = 0x20  — assert PAGE_RW read enable (PAGE_READ)
  //   0x02 = 0x31  — select advanced features page 3 (page in [7:4], bit0=1)
  //   loop: write address to 0x08 (PAGE_ADDRESS), read byte from 0x09 (PAGE_VALUE)
  //   0x17 = 0x00  — deassert PAGE_RW
  //   0x01 = 0x00  — return to user bank

  esp_err_t ret = WriteRegister(kRegFuncCfgAccess, kFuncCfgEn);
  if (ret != ESP_OK) return ret;

  ret = WriteRegister(kRegPageRw, kPageRwRead);
  if (ret != ESP_OK) { WriteRegister(kRegFuncCfgAccess, 0); return ret; }

  ret = WriteRegister(kRegPageSel,
                      (kAdvPageQuat << kPageNumShift) | kPageSelFixed);
  if (ret != ESP_OK) {
    WriteRegister(kRegPageRw, 0);
    WriteRegister(kRegFuncCfgAccess, 0);
    return ret;
  }

  // Read 8 bytes (4 × FP16) from base address 0x4C. Byte order is scalar-first: w, x, y, z
  // (raw[0-1]=w, [2-3]=x, [4-5]=y, [6-7]=z), matching the ST PoC's buff/sflp aliasing. (The PoC's
  // printf emits quat[1],quat[2],quat[3],quat[0] = x,y,z,w, which is a print order, not byte order.)
  for (uint8_t i = 0; i < 8; i++) {
    ret = WriteRegister(kRegPageAddress,
                        static_cast<uint8_t>(kAdvRegQuatBase + i));
    if (ret != ESP_OK) {
      WriteRegister(kRegPageRw, 0);
      WriteRegister(kRegFuncCfgAccess, 0);
      return ret;
    }
    ret = ReadRegister(kRegPageValue, &buf[i]);
    if (ret != ESP_OK) {
      WriteRegister(kRegPageRw, 0);
      WriteRegister(kRegFuncCfgAccess, 0);
      return ret;
    }
  }

  ret = WriteRegister(kRegPageRw, 0);
  if (ret != ESP_OK) { WriteRegister(kRegFuncCfgAccess, 0); return ret; }

  return WriteRegister(kRegFuncCfgAccess, 0);
}

void Lsm6dsv::DecodeImu(const uint8_t raw[14]) {
  // Byte layout from kRegOutTempL (0x20) with auto-increment:
  // [0-1] TEMP, [2-3] GX, [4-5] GY, [6-7] GZ, [8-9] AX, [10-11] AY, [12-13] AZ
  int16_t temp_raw = static_cast<int16_t>(static_cast<uint16_t>(raw[1])  << 8 | raw[0]);
  int16_t gx_raw   = static_cast<int16_t>(static_cast<uint16_t>(raw[3])  << 8 | raw[2]);
  int16_t gy_raw   = static_cast<int16_t>(static_cast<uint16_t>(raw[5])  << 8 | raw[4]);
  int16_t gz_raw   = static_cast<int16_t>(static_cast<uint16_t>(raw[7])  << 8 | raw[6]);
  int16_t ax_raw   = static_cast<int16_t>(static_cast<uint16_t>(raw[9])  << 8 | raw[8]);
  int16_t ay_raw   = static_cast<int16_t>(static_cast<uint16_t>(raw[11]) << 8 | raw[10]);
  int16_t az_raw   = static_cast<int16_t>(static_cast<uint16_t>(raw[13]) << 8 | raw[12]);

  data_.temperature_c = kTempOffset + static_cast<float>(temp_raw) * kTempSensitivity;

  const float asens = AccelSensitivity();
  data_.accel_mg = glm::vec3(static_cast<float>(ax_raw),
                             static_cast<float>(ay_raw),
                             static_cast<float>(az_raw)) * asens;

  const float gsens = GyroSensitivity();
  data_.gyro_mdps = glm::vec3(static_cast<float>(gx_raw),
                              static_cast<float>(gy_raw),
                              static_cast<float>(gz_raw)) * gsens;
}

void Lsm6dsv::DecodeAndNormalizeQuaternion(const uint8_t raw[8]) {
  // Component order from base 0x4C is w, x, y, z (PoC: sflp[0] is the scalar w):
  //   raw[0-1]=w, raw[2-3]=x, raw[4-5]=y, raw[6-7]=z, each FP16 little-endian.
  uint16_t bw = static_cast<uint16_t>(raw[1]) << 8 | raw[0];
  uint16_t bx = static_cast<uint16_t>(raw[3]) << 8 | raw[2];
  uint16_t by = static_cast<uint16_t>(raw[5]) << 8 | raw[4];
  uint16_t bz = static_cast<uint16_t>(raw[7]) << 8 | raw[6];

  float w = Float16ToFloat32(bw);
  float x = Float16ToFloat32(bx);
  float y = Float16ToFloat32(by);
  float z = Float16ToFloat32(bz);

  // glm::quat ctor is scalar-first: glm::quat(w, x, y, z). Keep the near-zero
  // guard — glm::normalize would produce NaNs for a (near-)zero quaternion.
  float norm = sqrtf(w * w + x * x + y * y + z * z);
  data_.quaternion       = (norm > 1e-6f) ? glm::normalize(glm::quat(w, x, y, z))
                                          : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
  data_.quaternion_valid = true;
  data_.quaternion_count++;
}

float Lsm6dsv::AccelSensitivity() const {
  switch (accel_fs_) {
    case AccelFs::kFs2g:  return kAccelSens2g;
    case AccelFs::kFs4g:  return kAccelSens4g;
    case AccelFs::kFs8g:  return kAccelSens8g;
    case AccelFs::kFs16g: return kAccelSens16g;
    default:              return kAccelSens8g;
  }
}

float Lsm6dsv::GyroSensitivity() const {
  switch (gyro_fs_) {
    case GyroFs::kFs125dps:  return kGyroSens125dps;
    case GyroFs::kFs250dps:  return kGyroSens250dps;
    case GyroFs::kFs500dps:  return kGyroSens500dps;
    case GyroFs::kFs1000dps: return kGyroSens1000dps;
    case GyroFs::kFs2000dps: return kGyroSens2000dps;
    case GyroFs::kFs4000dps: return kGyroSens4000dps;
    default:                 return kGyroSens1000dps;
  }
}

// ---------------------------------------------------------------------------
// SPI low-level helpers — use polling_transmit to match the working PoC
// ---------------------------------------------------------------------------

bool Lsm6dsv::AcquireBus() {
  // Hold the shared bus exclusive around a multi-transaction sequence so the EPD
  // (same host) cannot interleave its frame burst mid-sequence. Requires the
  // transactions inside to use polling_transmit (they do). The shared Winglet
  // SPI lock (timed) serializes the reader task, main-loop callers and the EPD,
  // so the driver's acquire below never waits (t-0532).
  if (!WingletSpiBus::Lock()) return false;
  if (spi_handle_ != nullptr) {
    spi_device_acquire_bus(spi_handle_, portMAX_DELAY);
  }
  return true;
}

void Lsm6dsv::ReleaseBus() {
  if (spi_handle_ != nullptr) {
    spi_device_release_bus(spi_handle_);
  }
  WingletSpiBus::Unlock();
}

esp_err_t Lsm6dsv::WriteRegister(Register reg, uint8_t value) {
  spi_transaction_t t = {};
  t.length     = 16;
  t.flags      = SPI_TRANS_USE_TXDATA;
  t.tx_data[0] = kSpiWriteFlag | static_cast<uint8_t>(reg);
  t.tx_data[1] = value;
  return spi_device_polling_transmit(spi_handle_, &t);
}

esp_err_t Lsm6dsv::WriteRegister(uint8_t reg_addr, uint8_t value) {
  return WriteRegister(static_cast<Register>(reg_addr), value);
}

esp_err_t Lsm6dsv::ReadRegister(Register reg, uint8_t* value) {
  spi_transaction_t t = {};
  t.length    = 16;
  t.rxlength  = 16;
  t.flags     = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
  t.tx_data[0] = kSpiReadFlag | static_cast<uint8_t>(reg);
  t.tx_data[1] = 0x00;
  esp_err_t ret = spi_device_polling_transmit(spi_handle_, &t);
  if (ret == ESP_OK) *value = t.rx_data[1];
  return ret;
}

esp_err_t Lsm6dsv::ReadRegisters(Register start_reg, uint8_t* buf, size_t len) {
  static constexpr size_t kMaxBurst = 32;
  if (len > kMaxBurst - 1) return ESP_ERR_INVALID_ARG;

  uint8_t tx[kMaxBurst] = {};
  uint8_t rx[kMaxBurst] = {};
  tx[0] = kSpiReadFlag | static_cast<uint8_t>(start_reg);

  spi_transaction_t t = {};
  t.length    = (1 + len) * 8;
  t.tx_buffer = tx;
  t.rx_buffer = rx;

  esp_err_t ret = spi_device_polling_transmit(spi_handle_, &t);
  if (ret == ESP_OK) memcpy(buf, rx + 1, len);
  return ret;
}

esp_err_t Lsm6dsv::WriteEmbRegister(Register reg, uint8_t value) {
  return WriteRegister(reg, value);
}

esp_err_t Lsm6dsv::ReadEmbRegister(Register reg, uint8_t* value) {
  return ReadRegister(reg, value);
}

esp_err_t Lsm6dsv::ModifyEmbRegister(Register reg, uint8_t mask, uint8_t value) {
  esp_err_t ret = WriteRegister(kRegFuncCfgAccess, kFuncCfgEn);
  if (ret != ESP_OK) return ret;

  uint8_t current = 0;
  ret = ReadEmbRegister(reg, &current);
  if (ret != ESP_OK) { WriteRegister(kRegFuncCfgAccess, 0); return ret; }

  current = (current & ~mask) | (value & mask);
  ret = WriteEmbRegister(reg, current);

  esp_err_t cleanup = WriteRegister(kRegFuncCfgAccess, 0);
  return (ret != ESP_OK) ? ret : cleanup;
}

float Lsm6dsv::Float16ToFloat32(uint16_t h) {
  uint32_t sign     = (h & 0x8000) >> 15;
  uint32_t exponent = (h & 0x7C00) >> 10;
  uint32_t mantissa = (h & 0x03FF);
  uint32_t f;

  if (exponent == 0) {
    if (mantissa == 0) {
      f = sign << 31;
    } else {
      exponent = 1;
      while ((mantissa & 0x0400) == 0) { mantissa <<= 1; exponent--; }
      mantissa &= 0x03FF;
      f = (sign << 31) | (((127 - 15) + exponent) << 23) | (mantissa << 13);
    }
  } else if (exponent == 0x1F) {
    f = (sign << 31) | (0xFF << 23) | (mantissa << 13);
  } else {
    f = (sign << 31) | ((exponent + (127 - 15)) << 23) | (mantissa << 13);
  }

  float result;
  __builtin_memcpy(&result, &f, sizeof(result));
  return result;
}

// ---------------------------------------------------------------------------
// INT2 ISR — notifies reader task with minimum latency
// ---------------------------------------------------------------------------

void IRAM_ATTR Lsm6dsv::Int2IsrHandler(void* arg) {
  Lsm6dsv* self = static_cast<Lsm6dsv*>(arg);
  BaseType_t higher_priority_task_woken = pdFALSE;
  vTaskNotifyGiveFromISR(self->reader_task_, &higher_priority_task_woken);
  portYIELD_FROM_ISR(higher_priority_task_woken);
}

// ---------------------------------------------------------------------------
// Sensor hub (I2C master on SDx/SCx)
// ---------------------------------------------------------------------------

esp_err_t Lsm6dsv::ShubResetMasterRegisters() {
  // Call with the sensor hub bank selected and the master off. After a WRITE_ONCE operation on SLV0, SLV0 no
  // longer reads: an SLV0-only read never ends (no ENDOP, no NACK), and in a multi-slave read SLV0 stores
  // nothing, so the other slaves' bytes shift down (seen as X = garbage, Y/Z = 0 on Winglet Rev B).
  // RST_MASTER_REGS clears that state; the slave configuration is written again afterwards.
  esp_err_t r = WriteRegister(kShubRegMasterConfig, 0);
  if (r == ESP_OK) r = WriteRegister(kShubRegMasterConfig, kMasterConfigRstRegs);
  esp_rom_delay_us(300);
  if (r == ESP_OK) r = WriteRegister(kShubRegMasterConfig, 0);
  return r;
}

template <typename Fn>
esp_err_t Lsm6dsv::InShubBankXlOff(Fn fn) {
  // The accelerometer data-ready triggers the sensor hub. Changing the hub configuration or switching the master
  // while it triggers (7.68 kHz here) left the master wedged and cut reads short (only the first 2 of 9 bytes
  // arrived). ST's sequence (lsm6dsv_STdC sensor hub example) configures the hub with the accelerometer off and
  // turns the accelerometer back on to trigger it.
  if (!AcquireBus()) return ESP_ERR_TIMEOUT;
  uint8_t ctrl1 = 0;
  esp_err_t ret = ReadRegister(kRegCtrl1, &ctrl1);
  if (ret == ESP_OK) ret = WriteRegister(kRegCtrl1, static_cast<uint8_t>(ctrl1 & 0xF0));  // ODR_XL off
  if (ret == ESP_OK) ret = WriteRegister(kRegFuncCfgAccess, kShubRegAccess);
  if (ret == ESP_OK) ret = fn();
  esp_err_t cleanup = WriteRegister(kRegFuncCfgAccess, 0);
  if (cleanup == ESP_OK) cleanup = WriteRegister(kRegCtrl1, ctrl1);
  ReleaseBus();
  return ret != ESP_OK ? ret : cleanup;
}

template <typename Fn>
esp_err_t Lsm6dsv::InShubBank(Fn fn) {
  if (!AcquireBus()) return ESP_ERR_TIMEOUT;
  esp_err_t ret = WriteRegister(kRegFuncCfgAccess, kShubRegAccess);
  if (ret == ESP_OK) {
    ret = fn();
  }
  esp_err_t cleanup = WriteRegister(kRegFuncCfgAccess, 0);
  ReleaseBus();
  return ret != ESP_OK ? ret : cleanup;
}

bool Lsm6dsv::ShubWaitStatus(uint8_t mask, uint32_t timeout_ms, uint8_t* status) {
  // Status bits may hold over from an earlier operation, so give the hub two full 60 Hz cycles on the new
  // configuration before trusting them.
  vTaskDelay(pdMS_TO_TICKS(kShubSettleMs));
  const int64_t deadline_us = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000;
  do {
    vTaskDelay(pdMS_TO_TICKS(10));
    if (!AcquireBus()) return false;
    esp_err_t ret = ReadRegister(static_cast<Register>(kRegStatusMasterMainpage), status);
    ReleaseBus();
    if (ret != ESP_OK) return false;
    if (*status & mask) return true;
  } while (esp_timer_get_time() < deadline_us);
  return false;
}

bool Lsm6dsv::ShubWriteRegister(uint8_t i2c_addr_7bit, uint8_t reg, uint8_t value) {
  if (spi_handle_ == nullptr) return false;
  esp_err_t ret = InShubBankXlOff([&]() {
    esp_err_t r = WriteRegister(kShubRegMasterConfig, 0);
    if (r == ESP_OK) r = WriteRegister(kShubRegSlv0Add, static_cast<uint8_t>(i2c_addr_7bit << 1));
    if (r == ESP_OK) r = WriteRegister(kShubRegSlv0Subadd, reg);
    if (r == ESP_OK) r = WriteRegister(kShubRegDatawriteSlv0, value);
    if (r == ESP_OK) r = WriteRegister(kShubRegSlv0Config, kShubOdr60Hz);
    uint8_t stale = 0;
    if (r == ESP_OK) r = ReadRegister(static_cast<Register>(kShubRegStatusMaster), &stale);  // Clear old flags.
    if (r == ESP_OK) r = WriteRegister(kShubRegMasterConfig, kMasterConfigWriteOnce | kMasterConfigMasterOn);
    return r;
  });
  if (ret != ESP_OK) return false;

  uint8_t status = 0;
  bool done = ShubWaitStatus(kStatusMasterWrOnceDone, 100, &status);
  ShubStop();
  if (!done) {
    ESP_LOGW(kTag, "Sensor hub write 0x%02X[0x%02X] timed out (status 0x%02X)", i2c_addr_7bit, reg, status);
    return false;
  }
  if (status & kStatusMasterNackMask) {
    ESP_LOGW(kTag, "Sensor hub write 0x%02X[0x%02X] NACK (status 0x%02X)", i2c_addr_7bit, reg, status);
    return false;
  }
  return true;
}

bool Lsm6dsv::ShubReadRegisters(uint8_t i2c_addr_7bit, uint8_t start_reg, uint8_t* buf, uint8_t len,
                                uint8_t* status_out) {
  if (spi_handle_ == nullptr || len == 0 || len > 7) return false;
  esp_err_t ret = InShubBankXlOff([&]() {
    esp_err_t r = ShubResetMasterRegisters();
    if (r == ESP_OK) r = WriteRegister(kShubRegSlv0Add, static_cast<uint8_t>((i2c_addr_7bit << 1) | 1));
    if (r == ESP_OK) r = WriteRegister(kShubRegSlv0Subadd, start_reg);
    if (r == ESP_OK) r = WriteRegister(kShubRegSlv0Config, kShubOdr60Hz | len);
    uint8_t stale = 0;
    if (r == ESP_OK) r = ReadRegister(static_cast<Register>(kShubRegStatusMaster), &stale);  // Clear old flags.
    if (r == ESP_OK) r = WriteRegister(kShubRegMasterConfig, kMasterConfigMasterOn);
    return r;
  });
  if (ret != ESP_OK) return false;

  uint8_t status = 0;
  bool done = ShubWaitStatus(kStatusMasterEndop, 100, &status);
  if (status_out != nullptr) *status_out = status;
  if (done) {
    ret = InShubBank([&]() { return ReadRegisters(static_cast<Register>(kShubRegSensorHub1), buf, len); });
  }
  ShubStop();
  if (!done || ret != ESP_OK) {
    ESP_LOGW(kTag, "Sensor hub read 0x%02X[0x%02X] failed (status 0x%02X)", i2c_addr_7bit, start_reg, status);
    return false;
  }
  if (status & kStatusMasterNackMask) {
    ESP_LOGW(kTag, "Sensor hub read 0x%02X[0x%02X] NACK (status 0x%02X)", i2c_addr_7bit, start_reg, status);
    return false;
  }
  return true;
}

bool Lsm6dsv::ShubStartContinuousRead(uint8_t i2c_addr_7bit, uint8_t start_reg, uint8_t len) {
  if (spi_handle_ == nullptr || len == 0 || len > kShubMaxContinuousBytes) return false;
  const uint8_t len0 = len > 7 ? 7 : len;
  const uint8_t len1 = len - len0;
  esp_err_t ret = InShubBankXlOff([&]() {
    const uint8_t read_addr = static_cast<uint8_t>((i2c_addr_7bit << 1) | 1);
    esp_err_t r = ShubResetMasterRegisters();
    if (r == ESP_OK) r = WriteRegister(kShubRegSlv0Add, read_addr);
    if (r == ESP_OK) r = WriteRegister(kShubRegSlv0Subadd, start_reg);
    if (r == ESP_OK) r = WriteRegister(kShubRegSlv0Config, kShubOdr60Hz | len0);
    if (r == ESP_OK && len1 > 0) {
      r = WriteRegister(kShubRegSlv1Add, read_addr);
      if (r == ESP_OK) r = WriteRegister(kShubRegSlv1Subadd, static_cast<uint8_t>(start_reg + len0));
      if (r == ESP_OK) r = WriteRegister(kShubRegSlv1Config, len1);
    }
    // AUX_SENS_ON[1:0] = number of slaves - 1.
    if (r == ESP_OK) r = WriteRegister(kShubRegMasterConfig, kMasterConfigMasterOn | (len1 > 0 ? 1 : 0));
    return r;
  });
  return ret == ESP_OK;
}

bool Lsm6dsv::ShubReadContinuous(uint8_t* buf, uint8_t len, bool* nack) {
  if (spi_handle_ == nullptr || len == 0 || len > kShubMaxContinuousBytes) return false;
  uint8_t status = 0;
  esp_err_t ret = InShubBank([&]() {
    esp_err_t r = ReadRegisters(static_cast<Register>(kShubRegSensorHub1), buf, len);
    if (r == ESP_OK) r = ReadRegister(static_cast<Register>(kShubRegStatusMaster), &status);
    return r;
  });
  if (nack != nullptr) *nack = (status & kStatusMasterNackMask) != 0;
  return ret == ESP_OK;
}

bool Lsm6dsv::ShubDebugRegisters(uint8_t* who_am_i, uint8_t* ctrl1, uint8_t* if_cfg, uint8_t* master_config,
                                 uint8_t* status_master) {
  if (spi_handle_ == nullptr) return false;
  if (!AcquireBus()) return false;
  esp_err_t ret = ReadRegister(kRegWhoAmI, who_am_i);
  if (ret == ESP_OK) ret = ReadRegister(kRegCtrl1, ctrl1);
  if (ret == ESP_OK) ret = ReadRegister(kRegIfCfg, if_cfg);
  ReleaseBus();
  if (ret != ESP_OK) return false;
  return InShubBank([&]() {
           esp_err_t r = ReadRegister(static_cast<Register>(kShubRegMasterConfig), master_config);
           if (r == ESP_OK) r = ReadRegister(static_cast<Register>(kShubRegStatusMaster), status_master);
           return r;
         }) == ESP_OK;
}

bool Lsm6dsv::ShubStop() {
  if (spi_handle_ == nullptr) return false;
  return InShubBankXlOff([&]() { return WriteRegister(kShubRegMasterConfig, 0); }) == ESP_OK;
}
