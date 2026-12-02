#include "winglet_app.hh"

#include <new>

#include "adsbee_server.hh"
#include "comms.hh"
#include "esp32_health_monitor.hh"  // main-loop stages (t-0532)
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "geo_utils.hh"
#include "object_dictionary.hh"
#include "peripherals/epd/gui/terrain_render.hh"     // SetScopeTerrainLoader
#include "peripherals/epd/gui/ui_settings_store.hh"  // UI settings in NVS, front light
#include "settings.hh"
#include "winglet_gdl90.hh"
#include "winglet_i2c.hh"

namespace {

constexpr float kKnotsToMetersPerSecond = 0.514444f;

float AWBToDeg(uint32_t awb) { return AWBToDegE7(awb) * 1e-7f; }

Fxl6408::Config GpioBConfig() {
    Fxl6408::Config cfg;
    cfg.i2c_address = Fxl6408::kI2cAddressAddrHigh;
    // Buttons: Expander B bits 0-3 are the 4 buttons, active-low. Inputs with internal pull-ups so an unpressed
    // button reads high.
    for (int i = 0; i < 4; i++) {
        cfg.pins[i].direction = Fxl6408::Direction::kInput;
        cfg.pins[i].pull = Fxl6408::PullMode::kPullUp;
    }
    return cfg;
}

Fxl6408::Config GpioAConfig() {
    Fxl6408::Config cfg;
    cfg.i2c_address = Fxl6408::kI2cAddressAddrLow;
    return cfg;
}

Bq27427::Config FuelGaugeConfig(const WingletBoardConfig& board) {
    Bq27427::Config cfg;
    cfg.design_capacity_mah = board.battery_design_capacity_mah;
    return cfg;
}

Buzzer::Config BuzzerConfig(const WingletBoardConfig& board) {
    Buzzer::Config cfg;
    if (board.buzzer_drive == WingletBoardConfig::BuzzerDrive::kI2sAmplifier) {
        cfg.drive = Buzzer::Drive::kI2sAmplifier;
    }
    return cfg;
}

DisplayEpdW21::Config EpdConfig(const WingletBoardConfig& board) {
    DisplayEpdW21::Config cfg;
    cfg.front_light_inverted = board.front_light_inverted;
    cfg.front_light_pwm_hz = board.front_light_pwm_hz;
    return cfg;
}

SdCard::Config SdConfig(const WingletBoardConfig& board) {
    SdCard::Config cfg;
    cfg.cd_active_low = board.sd_cd_active_low;
    return cfg;
}

Mmc5603::Config MagConfig(const WingletBoardConfig& board, Lsm6dsv* imu) {
    Mmc5603::Config cfg;
    if (board.mag_on_imu_sensor_hub) {
        cfg.sensor_hub = imu;
    }
    return cfg;
}

}  // namespace

WingletApp::Devices::Devices(const WingletBoardConfig& board_config)
    : board(board_config),
      gpio_a(GpioAConfig()),
      gpio_b(GpioBConfig()),
      mmc(MagConfig(board_config, &imu)),
      bq(FuelGaugeConfig(board_config)),
      buzzer(BuzzerConfig(board_config)),
      epd(EpdConfig(board_config)),
      fusion(imu, mmc),
      sd(SdConfig(board_config)),
      self_test({.board = board_config,
                 .gpio_b = gpio_b,
                 .buzzer = buzzer,
                 .sd = sd,
                 .mag = mmc,
                 .imu = imu,
                 .fuel_gauge = bq,
                 .charger = mp,
                 .epd = epd,
                 .fusion = fusion}),
      ui_store(&ui_nvs, &ui_wifi) {}

void WingletApp::Init(char part_rev) {
    // Revision letter from the part code selects Rev A / Rev B wiring (see winglet_board.hh).
    const WingletBoardConfig& board = WingletBoardConfigForRevLetter(part_rev);
    CONSOLE_INFO("WingletApp::Init", "Winglet %s (part code revision '%c'%s).", WingletRevName(board.rev),
                 board.rev_letter, board.rev_from_part_code ? "" : ", unknown: using Rev A");

    d_ = new (devices_storage_) Devices(board);
    Devices& d = *d_;

    // GPIO expanders first: other peripherals depend on them. Pulse the shared reset line before initialising either.
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    if (!Fxl6408::HardwareReset()) ESP_LOGE("WingletApp", "GPIO expander hardware reset failed");
    if (!d.gpio_a.Init()) ESP_LOGE("WingletApp", "FXL6408 A init failed");
    if (!d.gpio_b.Init()) ESP_LOGE("WingletApp", "FXL6408 B init failed");

    if (!d.ltr.Init()) ESP_LOGE("WingletApp", "LTR-329 init failed");
    if (board.has_aht20 && !d.aht.Init()) ESP_LOGE("WingletApp", "AHT20 init failed");
    if (!d.spl.Init()) ESP_LOGE("WingletApp", "SPL06-003 init failed");
    if (!board.mag_on_imu_sensor_hub && !d.mmc.Init()) ESP_LOGE("WingletApp", "MMC5603 init failed");
    if (!d.mp.Init()) ESP_LOGE("WingletApp", "MP2722 init failed");
    if (!d.bq.Init()) ESP_LOGE("WingletApp", "BQ27427 init failed");
    // Rev B reuses the CO sensor's ADC pins (GPIO1/2) for the amplifier's I2S bus.
    if (board.has_co_sensor && !d.co.Init()) ESP_LOGE("WingletApp", "CO sensor init failed");
    if (!d.buzzer.Init()) ESP_LOGE("WingletApp", "Buzzer init failed");
    if (!d.imu.Init(true)) ESP_LOGE("WingletApp", "LSM6DSV init failed");
    // The sensor hub runs on accelerometer data-ready, so the IMU must be up first.
    if (board.mag_on_imu_sensor_hub && !d.mmc.Init()) ESP_LOGE("WingletApp", "MMC5603 (IMU sensor hub) init failed");
    d.epd_ok = d.epd.Init();
    if (!d.epd_ok) {
        // Init() fails before the SPI device is added when the canvas framebuffer cannot be allocated, so there is
        // nothing to draw an error into: log it and never push frames.
        ESP_LOGE("WingletApp", "EPD init failed (canvas framebuffer %s): display disabled",
                 d.epd.canvas().ok() ? "ok" : "allocation failed");
    }
    if (!d.leds.Init()) ESP_LOGE("WingletApp", "WingletLeds init failed");
    // UI working storage in PSRAM; settings remembered in NVS (ui_* keys) and Wi-Fi on the RP2040's wifi_ap_enabled.
    // After adsbee_server.Init(): the store reads the settings pulled from the RP2040.
    if (!d.screens.Init(&d.ui_store, &d.ui_actions)) ESP_LOGE("WingletApp", "UI init failed: no PSRAM for the UI storage");

    // microSD (SDMMC 1-bit). Init succeeds even with no card; mounting is hot-plug driven from sd.Update().
    if (!d.sd.Init()) ESP_LOGE("WingletApp", "SD init failed");

    d.terrain.Init(&d.sd);
    winglet_ui::SetScopeTerrainLoader(&d.terrain);  // the traffic scope draws the loaded tiles

    // AHRS attitude and barometric altitude for the GDL90 output.
    WingletGDL90::SetSources(&d.fusion, &d.spl);

    if (d.epd_ok) d.epd.Display();  // Clear the screen.

    // AT+WINGLET_TEST requests from the RP2040 (ObjectDictionary::SetBytes, kAddrWingletTest), run by Update().
    object_dictionary.winglet_test_request_queue = xQueueCreate(2, sizeof(ObjectDictionary::WingletTestRequest));

    // GNSS diagnostics from the RP2040 (kAddrGnssDiag): this board asks for them, so it receives them.
    gnss_diag_rx_.mutex = xSemaphoreCreateMutex();
    if (gnss_diag_rx_.mutex != nullptr) object_dictionary.gnss_diag_rx = &gnss_diag_rx_;

    last_sps_update_us_ = esp_timer_get_time();
}

// The least time between two e-paper recoveries (t-0532).
static constexpr uint32_t kEpdRecoverIntervalMs = 60'000;

void WingletApp::Update() {
    if (d_ == nullptr) return;
    Devices& d = *d_;
    const WingletBoardConfig& board = d.board;

    Esp32HealthMonitor::SetStage(ESP32Health::kStageWLight);
    d.ltr.Update();
    const float ambient = d.ltr.GetAmbientLevel();
    if (!d.self_test.FrontLightOverrideActive()) {
        // Light setting (Auto = the ambient curve, or a fixed level); the ambient curve until the UI is up.
        const winglet_ui::Settings* ui_settings = d.screens.settings();
        if (ui_settings) {
            d.epd.SetFrontLight(winglet_ui::FrontLightLevel(*ui_settings, ambient));
        } else {
            d.epd.SetFrontLightForAmbient(ambient);
        }
    }

    // Front-panel buttons (Expander B, active-low), read once per loop for the self-test and the screen navigation.
    Esp32HealthMonitor::SetStage(ESP32Health::kStageWButtons);
    uint8_t button_bits = 0xFF;  // default: none pressed (active-low)
    d.gpio_b.ReadInputs(&button_bits);
    Esp32HealthMonitor::SetStage(ESP32Health::kStageWSelfTest);

    ObjectDictionary::WingletTestRequest test_request;
    if (object_dictionary.winglet_test_request_queue != nullptr &&
        xQueueReceive(object_dictionary.winglet_test_request_queue, &test_request, 0) == pdTRUE) {
        d.self_test.Run(test_request.command);
    }
    d.self_test.Update(button_bits);

    Esp32HealthMonitor::SetStage(ESP32Health::kStageWEnv);
    if (board.has_co_sensor) {
        d.co.Update();  // CO driver + serial log kept (Rev A); no CO in the UI or the LEDs.
    }
    if (board.has_aht20) {
        d.aht.Update();
    }
    d.spl.Update();
    // GNSS ground speed and track for the AHRS turn (centripetal) compensation and the 0x4C heading.
    Esp32HealthMonitor::SetStage(ESP32Health::kStageWFusion);
    const ObjectDictionary::RP2040DeviceStatus& rp2040 = object_dictionary.composite_device_status.rp2040;
    d.fusion.SetGnss(rp2040.gnss_fix_valid, static_cast<float>(rp2040.gnss_speed_kts) * kKnotsToMetersPerSecond,
                     rp2040.gnss_heading_deg);
    d.fusion.Update();  // drives mmc.Update() internally, then fuses IMU + mag
    Esp32HealthMonitor::SetStage(ESP32Health::kStageWPower);
    d.mp.Update();
    d.bq.Update();
    Esp32HealthMonitor::SetStage(ESP32Health::kStageWSd);
    d.sd.Update();  // hot-plug: mounts on insertion, unmounts on removal

    // Front-panel keys -> UI: the press edge only silences a sounding Warning, a short press fires on release, a long
    // press once at 800 ms (no short after it). Key-driven redraws skip the refresh cap.
    Esp32HealthMonitor::SetStage(ESP32Health::kStageWKeys);
    d.nav_keys.Update(button_bits, (uint32_t)(esp_timer_get_time() / 1000));
    if (d.screens.HandleKeys(d.nav_keys)) d.epd_refresh.NoteInput();

    Esp32HealthMonitor::SetStage(ESP32Health::kStageWBuzzer);
    d.buzzer.Update();  // advances the non-blocking frequency sweep (AT+WINGLET_TEST=SIREN)

    // Terrain: load the map tiles around the ownship (cheap no-op unless it or the range changed; at most one tile per
    // call, off the render path).
    Esp32HealthMonitor::SetStage(ESP32Health::kStageWTerrain);
    d.terrain.Update(rp2040.rx_position_available, AWBToDeg(rp2040.rx_position.latitude_awb),
                     AWBToDeg(rp2040.rx_position.longitude_awb), (float)d.screens.range_nm());

    sample_accumulator_++;
    const int64_t now = esp_timer_get_time();
    if (now - last_sps_update_us_ >= 1000000) {
        current_sps_ = sample_accumulator_;
        sample_accumulator_ = 0;
        last_sps_update_us_ = now;
    }
    if (now - last_log_us_ >= 500000) {  // 2 Hz
        last_log_us_ = now;
        LogSensorReadout(current_sps_, d);
    }

    Esp32HealthMonitor::SetStage(ESP32Health::kStageWGnssDiag);
    UpdateGnssDiag(now);
    Esp32HealthMonitor::SetStage(ESP32Health::kStageWUi);

    // UI model: rebuilt from the live sources every 200 ms (alerts, LEDs); a new Warning pushes a frame at once. The UI
    // never drives the buzzer.
    const uint32_t now_ms = (uint32_t)(now / 1000);
    if (d.screens.IsInitialized()) {
        winglet_ui::UiSources ui_src{
            .dict = adsbee_server.aircraft_dictionary,
            .rx_metrics = &adsbee_server.rp2040_aircraft_dictionary_metrics,
            .rp2040_status = &rp2040,
            .gnss_diag = gnss_diag_rx_us_ != 0 ? &gnss_diag_ : nullptr,
            .gnss_diag_age_s = gnss_diag_rx_us_ != 0 ? (double)(now - gnss_diag_rx_us_) / 1e6 : -1,
            .bq = d.bq,
            .mp = d.mp,
            .fusion = d.fusion,
            .spl = d.spl,
            .ltr = d.ltr,
            .comms = comms_manager,
            .sd_mounted = d.sd.IsMounted(),
            .board_rev_letter = board.rev_letter,
            .now_ms = now_ms,
        };
        if (d.screens.Update(ui_src)) d.epd_refresh.NoteUrgent();
    }

    // Status LEDs: port LEDs from the same derived rows as the status words; the four key backlights green / orange /
    // red flashing (500 ms phase).
    Esp32HealthMonitor::SetStage(ESP32Health::kStageWLeds);
    {
        const winglet_ui::LedState L = d.screens.Leds(((now_ms / 500) % 2) == 0);
        WingletLeds::Shade ports[5], keys[4];
        for (int i = 0; i < 5; i++) ports[i] = static_cast<WingletLeds::Shade>(L.ports[i]);
        for (int i = 0; i < 4; i++) keys[i] = static_cast<WingletLeds::Shade>(L.buttons[i]);
        d.leds.Render(ambient, ports, keys);
    }

    // Live screen on the EPD via non-blocking refreshes. RefreshPolicy pushes a frame as a differential (no-flash)
    // DisplayFast() at once after a key press or a new Warning, and for data-driven changes only if it changed and at
    // most ~1 Hz, with a full ghost-clearing refresh (DisplayFastRebase()) on the first frame and every
    // kPartialsPerFull partials (never while a Warning is up). After a pushed frame, kSettlePasses settle passes
    // re-drive the pixels that frame changed (DisplaySettle(), t-0543), then a static screen goes quiet. Data-driven
    // frames are drawn when the panel is idle; a frame for a key press or a new Warning is drawn at once, even while the
    // panel is still refreshing (draw-ahead, t-0531: the canvas is only read during a push), and pushed the moment the
    // panel is idle, so the redraw time is not added to the key response.
    // e-paper recovery (t-0532): a bounded wait or the SPI bus lock timed out, or BUSY has stayed high longer than any
    // refresh takes: reset the controller and push the next frame as a full refresh. At most once a minute, so a
    // panel that stays broken costs one bounded attempt per minute instead of freezing the loop.
    bool epd_busy = d.epd_ok && d.epd.IsBusy();
    if (d.epd_ok) {
        if (!epd_busy) {
            epd_busy_since_ms_ = 0;
        } else if (epd_busy_since_ms_ == 0) {
            epd_busy_since_ms_ = now_ms | 1;
        }
        // Signed differences: the marks are stored as now_ms | 1 (0 means none), which can be one ms ahead of now_ms
        // in the pass that sets them; an unsigned difference then wrapped to 4 billion and every refresh that started
        // on an even millisecond looked "stuck" (a spurious re-init and full refresh, at most once a minute).
        const bool busy_stuck =
            epd_busy && static_cast<int32_t>(now_ms - epd_busy_since_ms_) > static_cast<int32_t>(DisplayEpdW21::kBusyTimeoutMs);
        const bool may_recover = epd_recover_ms_ == 0 ||
                                 static_cast<int32_t>(now_ms - epd_recover_ms_) >= static_cast<int32_t>(kEpdRecoverIntervalMs);
        if ((d.epd.NeedsRecovery() || busy_stuck) && may_recover) {
            if (busy_stuck) Esp32HealthMonitor::NoteTimeout(ESP32Health::kSiteEpdBusy);
            Esp32HealthMonitor::SetStage(ESP32Health::kStageWEpdRecover);
            ESP_LOGW("WingletApp", "e-paper %s: re-initialising", busy_stuck ? "BUSY stuck high" : "timed out");
            d.epd.Recover();
            d.epd_refresh.NoteUrgent();  // push the current screen again (full refresh: the driver re-stages its base)
            epd_ahead_ = winglet_ui::RefreshKind::kNone;
            epd_recover_ms_ = now_ms | 1;
            epd_busy_since_ms_ = 0;
            epd_busy = d.epd.IsBusy();
        }
    }
    Esp32HealthMonitor::SetStage(ESP32Health::kStageWEpdPush);
    if (d.epd_ok && d.screens.IsInitialized()) {
        // A/B hook AT+WINGLET_TEST=EPD,... (RAM only; t-0531, t-0543). STYLE NEW reproduces the t-0465..t-0532
        // loop (full on screen change, 6 settle passes of the unchanged image, also after a full).
        const DisplayEpdW21::Tuning& tune = d.epd.tuning();
        const bool style_new = tune.style == epd::Style::kNew;
        if (tune.style != epd_style_ || d.epd.restage_seq() != epd_restage_seq_) {
            // the driver re-stages (full refresh) on its next push: make there be one
            epd_style_ = tune.style;
            epd_restage_seq_ = d.epd.restage_seq();
            d.epd_refresh.NoteUrgent();
        }
        {
            const int n = tune.settle_passes;
            d.epd_refresh.set_settle_passes(n >= 0 ? n : (style_new ? 6 : winglet_ui::RefreshPolicy::kSettlePasses));
            d.epd_refresh.set_full_on_screen_change(style_new || winglet_ui::RefreshPolicy::kFullOnScreenChange);
            d.epd_refresh.set_settle_after_full(style_new);
            d.epd_refresh.set_partials_per_full(tune.partials_per_full >= 0 ? tune.partials_per_full
                                                                            : winglet_ui::RefreshPolicy::kPartialsPerFull);
        }
        if (tune.style == epd::Style::kOld) {
            // The original jason/winglet loop: whenever the panel is idle, draw and push a partial (no dirty check,
            // no rate cap, no full refresh after the first frame), so the screen refreshes back to back.
            if (!epd_busy) {
                Esp32HealthMonitor::SetStage(ESP32Health::kStageWEpdDraw);
                const int64_t t0 = esp_timer_get_time();
                d.screens.Draw(d.epd.canvas());
                d.epd.RecordDraw((uint32_t)(esp_timer_get_time() - t0));
                Esp32HealthMonitor::SetStage(ESP32Health::kStageWEpdPush);
                d.epd.DisplayFast();
            }
            epd_ahead_ = winglet_ui::RefreshKind::kNone;
            return;
        }
        const auto draw_and_decide = [&]() {
            Esp32HealthMonitor::SetStage(ESP32Health::kStageWEpdDraw);
            const int64_t t0 = esp_timer_get_time();
            d.screens.Draw(d.epd.canvas());
            const uint32_t hash =
                winglet_ui::RefreshPolicy::HashFrame(d.epd.canvas().data(), d.epd.canvas().byte_size());
            d.epd.RecordDraw((uint32_t)(esp_timer_get_time() - t0));
            Esp32HealthMonitor::SetStage(ESP32Health::kStageWEpdPush);
            return d.epd_refresh.Decide(hash, d.screens.current_screen(), now_ms, d.screens.warning_up());
        };
        const auto push = [&](winglet_ui::RefreshKind kind) {
            if (kind == winglet_ui::RefreshKind::kFull) {
                d.epd.DisplayFastRebase();  // full OTP refresh + new partial base, non-blocking
            } else if (kind == winglet_ui::RefreshKind::kPartial) {
                d.epd.DisplayFast();  // OTP partial against the previous frame, non-blocking
            } else if (kind == winglet_ui::RefreshKind::kSettle) {
                d.epd.DisplaySettle();  // re-drive the last change, non-blocking
            }
        };
        if (!epd_busy && d.epd.FollowUpPending()) {
            d.epd.PushFollowUp();  // second half of an inverse clean (FULL,INV); a key frame drawn ahead waits for it
        } else if (!epd_busy) {
            if (epd_ahead_ != winglet_ui::RefreshKind::kNone) {
                push(epd_ahead_);  // drawn ahead while the panel was busy
                epd_ahead_ = winglet_ui::RefreshKind::kNone;
            } else if (!d.epd_refresh.WantsFrame(d.screens.current_screen(), now_ms)) {
                if (d.epd_refresh.TakeSettlePass()) d.epd.DisplaySettle();  // re-drive the last change, non-blocking
            } else {
                push(draw_and_decide());
            }
        } else if (d.epd_refresh.input_pending()) {
            // Draw-ahead. A later key press while still busy redraws it; a full refresh owed by an earlier draw stays.
            const winglet_ui::RefreshKind kind = draw_and_decide();
            if (epd_ahead_ != winglet_ui::RefreshKind::kFull &&
                (kind == winglet_ui::RefreshKind::kFull || kind == winglet_ui::RefreshKind::kPartial)) {
                epd_ahead_ = kind;
            }
        }
    }
}

void WingletApp::UpdateGnssDiag(int64_t now_us) {
    if (object_dictionary.gnss_diag_rx == nullptr) return;
    // Take the latest complete block (the SPI task copies it in under the mutex).
    if (xSemaphoreTake(gnss_diag_rx_.mutex, 0) == pdTRUE) {
        if (gnss_diag_rx_.num_received != gnss_diag_seen_) {
            gnss_diag_seen_ = gnss_diag_rx_.num_received;
            gnss_diag_ = gnss_diag_rx_.latest;
            gnss_diag_rx_us_ = now_us;
        }
        xSemaphoreGive(gnss_diag_rx_.mutex);
    }
    // Ask once a second, one request at a time (a request the RP2040 never answers is given up after 5 s).
    static constexpr int64_t kRequestIntervalUs = 1'000'000, kRequestTimeoutUs = 5'000'000;
    const int64_t since = now_us - gnss_diag_request_us_;
    if (since < kRequestIntervalUs || (gnss_diag_pending_ && since < kRequestTimeoutUs)) return;
    gnss_diag_request_us_ = now_us;
    gnss_diag_pending_ = object_dictionary.RequestSCCommand(ObjectDictionary::SCCommandRequestWithCallback{
        .request = {.command = ObjectDictionary::SCCommand::kCmdWriteToSlaveRequireAck,
                    .addr = ObjectDictionary::Address::kAddrGnssDiag,
                    .offset = 0,
                    .len = sizeof(GnssDiag)},
        .complete_callback = [this]() { gnss_diag_pending_ = false; }});
}

void WingletApp::LogSensorReadout(uint32_t sps, const Devices& d) {
    ESP_LOGI("WingletApp",
             "SPS:%3u | "
             "L:%7.2f c0:%5u c1:%5u | "
             "T_a:%5.2fC H:%5.2f%% | "
             "P:%8.2f T_s:%5.2fC A:%7.2fm | "
             "Mx:%7.2f My:%7.2f Mz:%7.2f uT | "
             "CO:%s%.0fppm(%d-%dmV) | "
             "PG:%d | "
             "SOC:%s%u%% Pwr:%s%dmW | "
             "Q:%s w:%6.3f x:%6.3f y:%6.3f z:%6.3f | "
             "Hdg:%6.1f P:%6.1f R:%6.1f %s%s",
             (unsigned)sps, d.ltr.GetLux(), d.ltr.GetCh0Raw(), d.ltr.GetCh1Raw(), d.aht.GetTemperatureCelsius(),
             d.aht.GetRelativeHumidity(), d.spl.GetPressureHpa(), d.spl.GetTemperatureCelsius(),
             d.spl.GetAltitudeMeters(), d.mmc.GetMagneticFieldXUt(), d.mmc.GetMagneticFieldYUt(),
             d.mmc.GetMagneticFieldZUt(), d.co.IsDataValid() ? "" : "?", d.co.GetCoPpm(), d.co.GetVoutMv(),
             d.co.GetVrefMv(), d.mp.IsPowerGood() ? 1 : 0, d.bq.IsDataValid() ? "" : "?", d.bq.GetStateOfChargePct(),
             d.bq.IsDataValid() ? "" : "?", d.bq.GetAveragePowerMw(), d.imu.IsQuaternionValid() ? "ok" : "--",
             d.imu.GetQuaternion().w, d.imu.GetQuaternion().x, d.imu.GetQuaternion().y, d.imu.GetQuaternion().z,
             d.fusion.GetHeadingDeg(), d.fusion.GetPitchDeg(), d.fusion.GetRollDeg(), d.fusion.IsValid() ? "" : "imu?",
             d.fusion.IsCalibrated() ? "" : "cal?");
}
