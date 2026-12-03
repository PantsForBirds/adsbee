#include "winglet_app.hh"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <new>
#include <strings.h>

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
    {
        // Synthetic key presses (t-0560, AT+WINGLET_TEST=KEY / KEYS): held down in the raw bits, so they take the same
        // debounce / event path as a finger. KEYS presses only UP / DOWN and stops on a settings or GNSS-options screen.
        const uint32_t ms = (uint32_t)(esp_timer_get_time() / 1000);
        KeyInjector& in = inject_;
        if (in.mask && static_cast<int32_t>(ms - in.until_ms) >= 0) in.mask = 0;
        if (!in.mask && in.left && static_cast<int32_t>(ms - in.next_ms) >= 0) {
            using winglet_ui::ScreenId;
            const int scr = d.screens.current_screen();
            if (scr == (int)ScreenId::kSettings || scr == (int)ScreenId::kOptions || scr == (int)ScreenId::kGopts ||
                scr == (int)ScreenId::kGclear || scr == (int)ScreenId::kGresult) {
                CONSOLE_PRINTF("KEYS: stopped after %lu presses: on a settings / GNSS options screen\r\n",
                               (unsigned long)in.done);
                in.left = 0;
            } else {
                in.seed = in.seed * 1664525u + 1013904223u;
                const uint32_t r = in.seed >> 8;
                in.mask = (r & 1) ? 0x08 : 0x02;  // UP : DOWN
                in.until_ms = ms + 60 + (r >> 1) % 141;  // hold 60..200 ms
                const uint32_t span = in.gap_max_ms > in.gap_min_ms ? in.gap_max_ms - in.gap_min_ms : 0;
                in.next_ms = in.until_ms + in.gap_min_ms + (span ? (r >> 9) % (span + 1) : 0);
                in.left--;
                in.done++;
                if (!in.left) CONSOLE_PRINTF("KEYS: %lu presses done\r\n", (unsigned long)in.done);
            }
        }
        button_bits &= (uint8_t)~in.mask;
    }
    Esp32HealthMonitor::SetStage(ESP32Health::kStageWSelfTest);

    ObjectDictionary::WingletTestRequest test_request;
    if (object_dictionary.winglet_test_request_queue != nullptr &&
        xQueueReceive(object_dictionary.winglet_test_request_queue, &test_request, 0) == pdTRUE) {
        if (!HandleKeyTest(test_request.command)) d.self_test.Run(test_request.command);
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
    {
        // t-0560: keys without a long-press meaning on this screen act on the press edge (EPD,PRESSEDGE). Every event
        // that leads to a frame opens a latency record (contact = the first raw sample of the press).
        const uint32_t key_ms = (uint32_t)(esp_timer_get_time() / 1000);
        d.nav_keys.Update(button_bits, key_ms);
        winglet_ui::Shell::KeyFires fires;
        // t-0572 (EPD,PREEMPT): a key with a long meaning also acts on its press edge; a completed hold replaces it.
        const int from_screen = d.screens.current_screen();
        for (int k = 0; k < 4; k++)  // a long press is labelled with the screen of its press (before any pre-empt)
            if (d.nav_keys.press_events() & (1u << k)) press_from_[k] = (uint8_t)from_screen;
        const bool key_event = d.screens.HandleKeys(d.nav_keys, d.epd.tuning().key_press_edge, &fires,
                                                    d.epd.tuning().key_preempt);
        if (key_event) d.epd_refresh.NoteInput();
        d.epd_refresh.NoteKeys(d.nav_keys.raw_down(), key_event, key_ms);
        if (fires.press_edge | fires.release | fires.longp) {
            const winglet_ui::PanelState panel = PanelStateNow();
            for (int k = 0; k < 4; k++) {
                const uint8_t m = (uint8_t)(1u << k);
                const winglet_ui::KeyFire f = (fires.press_edge & m) ? winglet_ui::KeyFire::kPressEdge
                                              : (fires.release & m) ? winglet_ui::KeyFire::kRelease
                                                                    : winglet_ui::KeyFire::kLong;
                if ((fires.press_edge | fires.release | fires.longp) & m)
                    keylat_.OnEvent(k, f, d.nav_keys.contact_ms(k), key_ms, panel,
                                    f == winglet_ui::KeyFire::kLong && press_from_[k] != 0xFF ? press_from_[k] : from_screen);
            }
        }
    }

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
    {
        // Test input (t-0577, EPD,ATT,RAMP,<deg/s>): pitch a +-10 deg triangle at that rate, roll twice it.
        const int ramp = d.epd.tuning().att_ramp_dps;
        if (ramp > 0) {
            const double ph = std::fmod((double)now_ms * ramp / 1000.0, 40.0);
            const double pitch = ph < 20 ? ph - 10 : 30 - ph;
            d.screens.set_ahrs_test(true, pitch, 2 * pitch);
        } else {
            d.screens.set_ahrs_test(false);
        }
    }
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
            epd_running_key_ = false;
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
            // Key latency (t-0560): quiet window, settle delay, cleanups only when the keys are idle.
            d.epd_refresh.set_quiet_ms(tune.quiet_ms > 0 ? (uint32_t)tune.quiet_ms : 0);
            d.epd_refresh.set_settle_delay_ms(tune.settle_delay_ms > 0 ? (uint32_t)tune.settle_delay_ms : 0);
            d.epd_refresh.set_clean_idle_ms(tune.clean_idle_ms > 0 ? (uint32_t)tune.clean_idle_ms : 0);
        }
        if (!epd_busy && epd_key_outstanding_) {
            keylat_.OnIdle(now_ms);  // the key frame is complete
            epd_key_outstanding_ = false;
        }
        // Live attitude page (t-0572, EPD,ATT,...): back-to-back partials of the newest attitude sample while the page
        // is shown (no ~1 Hz cap, no settle passes), 1 Hz while the attitude is steady, a ghost-clearing full every
        // att_partials_per_full live partials. LIVE OFF = the t-0560 page (~1 Hz, 200 ms old data, settle passes).
        const bool on_att = d.screens.current_screen() == (int)winglet_ui::ScreenId::kAtt;
        const bool att_live = tune.att_live && on_att && tune.style == epd::Style::kFix;
        d.epd_refresh.set_live(att_live ? (int)winglet_ui::ScreenId::kAtt : -1);
        if (!att_live) live_ahead_ = winglet_ui::RefreshKind::kNone;
        d.epd_refresh.set_live_force(tune.att_force);
        d.epd_refresh.set_live_partials_per_full(tune.att_partials_per_full);
        live_att_.threshold_cdeg = tune.att_force ? 0 : tune.att_threshold_cdeg;
        {
            // EXPERIMENTAL ATT,LUT: a register LUT on this page only (the driver re-stages with a full on each switch)
            const bool want = att_live && tune.att_lut >= 0;
            if (want != att_lut_on_) {
                DisplayEpdW21::Tuning t = tune;
                if (want) {
                    att_saved_lut_ = t.lut;
                    att_saved_lut_frames_ = t.lut_frames;
                    t.lut = t.att_lut;
                    t.lut_frames = t.att_lut_frames;
                } else {
                    t.lut = att_saved_lut_;
                    t.lut_frames = att_saved_lut_frames_;
                }
                att_lut_on_ = want;
                d.epd.SetTuning(t);  // tune (a reference to the driver's tuning) now holds t
                epd_restage_seq_ = d.epd.restage_seq();
                d.epd_refresh.NoteUrgent();
            }
        }
        if (att_live) {
            // t-0577 instrument: new attitude samples reaching the UI loop, live / steady time
            const uint64_t fused_us = d.fusion.FusedSampleUs();
            if (fused_us != last_fused_us_) {
                last_fused_us_ = fused_us;
                keylat_.OnSourceSample();
            }
            keylat_.OnLiveState(now_ms, live_att_.Moving(now_ms));
        }
        if (att_live && !epd_busy && live_ahead_ == winglet_ui::RefreshKind::kNone) {
            // the newest fused sample (fusion ran earlier in this loop pass), not the one of the last 200 ms frame;
            // not while a frame drawn ahead waits for its push (the frame, and its sample time, are that frame's)
            RefreshLiveAttitude(now_ms);
        }
        if (!epd_busy) epd_running_live_ = false;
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
        bool decided_input = false;  // the last draw_and_decide() carried a key / urgent frame
        const auto draw_and_decide = [&]() {
            Esp32HealthMonitor::SetStage(ESP32Health::kStageWEpdDraw);
            const int64_t t0 = esp_timer_get_time();
            decided_input = d.epd_refresh.input_pending();
            if (decided_input) keylat_.OnDraw((uint32_t)(t0 / 1000));
            d.screens.Draw(d.epd.canvas());
            const uint32_t hash =
                winglet_ui::RefreshPolicy::HashFrame(d.epd.canvas().data(), d.epd.canvas().byte_size());
            const uint32_t draw_us = (uint32_t)(esp_timer_get_time() - t0);
            d.epd.RecordDraw(draw_us);
            keylat_.OnDrawTime(d.screens.current_screen(), draw_us);
            if (on_att) att_draw_ms_ = (draw_us + 999) / 1000;
            Esp32HealthMonitor::SetStage(ESP32Health::kStageWEpdPush);
            const winglet_ui::RefreshKind kind =
                d.epd_refresh.Decide(hash, d.screens.current_screen(), now_ms, d.screens.warning_up());
            // the attitude in this frame is the one on the glass once it is pushed (t-0577)
            if (on_att && kind != winglet_ui::RefreshKind::kNone)
                live_att_.Drawn(d.screens.ahrs_pitch(), d.screens.ahrs_roll(), d.screens.ahrs_valid(),
                               d.screens.ahrs_tag());
            return kind;
        };
        const auto push = [&](winglet_ui::RefreshKind kind, bool key_frame, bool aborted = false) {
            if (kind == winglet_ui::RefreshKind::kNone) return;
            epd_running_key_ = key_frame;
            epd_running_live_ = false;
            const uint32_t push_ms = (uint32_t)(esp_timer_get_time() / 1000);
            if (key_frame) {
                keylat_.OnPush(push_ms, aborted, d.screens.current_screen());
                epd_key_outstanding_ = true;
            }
            if (on_att) {
                // the attitude on the glass from now (live or not: also a key / urgent frame of the page)
                const bool steady = !live_att_.Pushed(push_ms);
                if (d.epd_refresh.last_was_live() && !key_frame) {
                    epd_running_live_ = kind == winglet_ui::RefreshKind::kPartial;
                    live_push_ms_ = push_ms;
                    keylat_.OnLivePush(push_ms, att_live ? att_sample_ms_ : push_ms, steady, live_att_.pitch,
                                       live_att_.roll);
                }
            }
            if (kind == winglet_ui::RefreshKind::kFull) {
                d.epd.DisplayFastRebase();  // full OTP refresh + new partial base, non-blocking
            } else if (kind == winglet_ui::RefreshKind::kPartial) {
                d.epd.DisplayFast();  // OTP partial against the previous frame, non-blocking
            } else if (kind == winglet_ui::RefreshKind::kSettle) {
                d.epd.DisplaySettle();  // re-drive the last change, non-blocking
            }
        };
        if (!epd_busy && d.epd.FollowUpPending()) {
            epd_running_key_ = false;
            d.epd.PushFollowUp();  // second half of an inverse clean (FULL,INV); a key frame drawn ahead waits for it
        } else if (!epd_busy) {
            if (epd_ahead_ != winglet_ui::RefreshKind::kNone) {
                push(epd_ahead_, true);  // drawn ahead while the panel was busy
                epd_ahead_ = winglet_ui::RefreshKind::kNone;
                live_ahead_ = winglet_ui::RefreshKind::kNone;
            } else if (live_ahead_ != winglet_ui::RefreshKind::kNone && att_live) {
                push(live_ahead_, false);  // live attitude frame drawn in the end of the last partial (t-0572)
                live_ahead_ = winglet_ui::RefreshKind::kNone;
            } else if (!d.epd_refresh.WantsFrame(d.screens.current_screen(), now_ms)) {
                // re-drive the last change, non-blocking; held while the keys are active (t-0560 quiet window)
                if (d.epd_refresh.TakeSettlePass(now_ms)) {
                    epd_running_key_ = false;
                    d.epd.DisplaySettle();
                }
            } else {
                const winglet_ui::RefreshKind kind = draw_and_decide();
                push(kind, decided_input);
            }
        } else {
            if (d.epd_refresh.input_pending()) {
                // Draw-ahead. A later key press while still busy redraws it; a full refresh owed by an earlier draw stays.
                live_ahead_ = winglet_ui::RefreshKind::kNone;  // the canvas is the key frame now
                const winglet_ui::RefreshKind kind = draw_and_decide();
                if (epd_ahead_ != winglet_ui::RefreshKind::kFull &&
                    (kind == winglet_ui::RefreshKind::kFull || kind == winglet_ui::RefreshKind::kPartial)) {
                    epd_ahead_ = kind;
                    epd_ahead_abort_tried_ = false;
                }
            }
            else if (att_live && tune.att_ahead && epd_running_live_ && live_ahead_ == winglet_ui::RefreshKind::kNone &&
                     epd_ahead_ == winglet_ui::RefreshKind::kNone) {
                // Live attitude draw-ahead (t-0572, ATT,AHEAD): start the next frame one draw time (+5 ms) before the
                // running partial is expected to end, so the push follows its end at once and the sample is no older
                // than with a draw after it.
                const DisplayEpdW21::TimingStat& b = d.epd.timing().busy[(int)DisplayEpdW21::RefreshClass::kPartial];
                const uint32_t typical_ms = b.n ? b.mean_us() / 1000 : 363;
                // t-0577: retried every pass until the partial ends (t-0572 gave up after one check, so an attitude
                // that had not moved enough at that instant waited for the idle panel plus a draw)
                if (now_ms - live_push_ms_ + att_draw_ms_ + 5 >= typical_ms) {
                    RefreshLiveAttitude(now_ms);
                    if (d.epd_refresh.WantsFrame(d.screens.current_screen(), now_ms)) {
                        const winglet_ui::RefreshKind kind = draw_and_decide();
                        if (kind == winglet_ui::RefreshKind::kPartial || kind == winglet_ui::RefreshKind::kFull)
                            live_ahead_ = kind;
                    }
                }
            }
            // EXPERIMENTAL abort-on-key (t-0560, EPD,ABORT): stomp a running non-key update with the key frame.
            // t-0572 (EPD,ATT,KEYABORT, default ON): a running live attitude partial is always stomped (RST).
            const bool live_abort = epd_running_live_ && tune.att_key_abort;
            if (epd_ahead_ == winglet_ui::RefreshKind::kPartial && !epd_ahead_abort_tried_ &&
                (live_abort || ((!epd_running_key_ || tune.abort_key) &&
                                tune.abort_mode != DisplayEpdW21::Tuning::AbortMode::kOff))) {
                epd_ahead_abort_tried_ = true;
                if (d.epd.AbortForKey(live_abort)) {
                    d.epd_refresh.NoteAbort();  // one cleanup once the keys are idle
                    push(epd_ahead_, true, /*aborted=*/true);
                    epd_ahead_ = winglet_ui::RefreshKind::kNone;
                }
            }
        }
    }
}

void WingletApp::RefreshLiveAttitude(uint32_t now_ms) {
    // The newest attitude into the frame (fusion output of this loop pass, or the RAMP test input) and whether it
    // is worth a frame against the attitude on the glass (t-0572, t-0577).
    Devices& d = *d_;
    d.screens.RefreshAhrs(d.fusion);
    att_sample_ms_ = d.epd.tuning().att_ramp_dps > 0 ? now_ms : (uint32_t)(d.fusion.FusedSampleUs() / 1000);
    const bool at_rest = d.epd.tuning().att_ramp_dps == 0 && d.fusion.GetAhrsStatus().active &&
                         d.fusion.GetAhrsStatus().at_rest;
    d.epd_refresh.set_live_due(
        live_att_.Due(d.screens.ahrs_pitch(), d.screens.ahrs_roll(), d.screens.ahrs_valid(), now_ms, at_rest,
                      d.screens.ahrs_tag()));
}

winglet_ui::PanelState WingletApp::PanelStateNow() const {
    using winglet_ui::PanelState;
    const DisplayEpdW21& epd = d_->epd;
    if (!d_->epd_ok || !epd.RefreshRunning()) return PanelState::kIdle;
    if (epd_running_key_) return PanelState::kKey;
    switch (epd.RunningClass()) {
        case DisplayEpdW21::RefreshClass::kPartial: return PanelState::kContent;
        case DisplayEpdW21::RefreshClass::kSettle: return PanelState::kSettle;
        case DisplayEpdW21::RefreshClass::kFull: return epd.RunningIsMode1Full() ? PanelState::kFull : PanelState::kClean;
        default: return PanelState::kOther;
    }
}

bool WingletApp::HandleKeyTest(const char* command) {
    // KEYLAT[,RESET] | KEY,<UP|DOWN|OK|BACK>[,hold ms] | KEYS,<n>[,seed[,min gap[,max gap]]] | KEYS,STOP (t-0560)
    char buf[ObjectDictionary::WingletTestRequest::kCommandMaxLen + 1];
    strncpy(buf, command, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    char* tok[6] = {};
    int n = 0;
    char* save = nullptr;
    for (char* t = strtok_r(buf, ",", &save); t && n < 6; t = strtok_r(nullptr, ",", &save)) tok[n++] = t;
    if (n == 0) return false;
    const auto arg = [&](int i, uint32_t def) { return (i < n && tok[i][0]) ? (uint32_t)strtoul(tok[i], nullptr, 0) : def; };
    Devices& d = *d_;
    if (strcasecmp(tok[0], "KEYLAT") == 0) {
        // Paced: the RP2040 keeps only ObjectDictionary::kLogMessageQueueDepth (10) queued ESP32 messages and drops the
        // oldest, so a burst of 20 lines loses its start. 50 ms per line blocks the loop ~1 s (diagnostic only).
#define KEYLAT_PRINTF(...)                     \
    do {                                       \
        CONSOLE_PRINTF(__VA_ARGS__);           \
        vTaskDelay(pdMS_TO_TICKS(50));         \
    } while (0)
        KEYLAT_PRINTF("[WINGLET_TEST] %s\r\n", command);
        if (n > 1 && strcasecmp(tok[1], "RESET") == 0) {
            keylat_.Reset();
            d.epd.ResetAbortStats();
            KEYLAT_PRINTF("KEYLAT: reset\r\n");
            return true;
        }
        keylat_.set_screen_name([](int s) { return winglet_ui::ScreenName((winglet_ui::ScreenId)s); });
        keylat_.Print([](const char* line) { KEYLAT_PRINTF("%s\r\n", line); });
        keylat_.SetFifoSamples((uint32_t)(d.fusion.GetAhrsStatus().sample_rate_hz + 0.5f));
        keylat_.PrintScreens([](const char* line) { KEYLAT_PRINTF("%s\r\n", line); });
        const DisplayEpdW21::AbortStats& a = d.epd.abort_stats();
        KEYLAT_PRINTF("KEYLAT: abort tried=%lu stopped=%lu not_stopped=%lu skipped(gap)=%lu skipped(full)=%lu "
                       "busy_low_in_reset=%lu; aborted content=%lu settle=%lu clean/full=%lu\r\n",
                       (unsigned long)a.tried, (unsigned long)a.stopped, (unsigned long)a.not_stopped,
                       (unsigned long)a.skipped_gap, (unsigned long)a.skipped_full, (unsigned long)a.busy_low_in_reset,
                       (unsigned long)a.by_class[(int)DisplayEpdW21::RefreshClass::kPartial],
                       (unsigned long)a.by_class[(int)DisplayEpdW21::RefreshClass::kSettle],
                       (unsigned long)a.by_class[(int)DisplayEpdW21::RefreshClass::kFull]);
        if (a.stop.n) {
            KEYLAT_PRINTF("KEYLAT: abort stop (to BUSY low) mean=%lu max=%lu us; re-init total mean=%lu max=%lu us; "
                           "aborted after mean=%lu ms, its remaining mean=%lu ms\r\n",
                           (unsigned long)a.stop.mean_us(), (unsigned long)a.stop.max_us, (unsigned long)a.reinit.mean_us(),
                           (unsigned long)a.reinit.max_us, (unsigned long)(a.elapsed.mean_us() / 1000),
                           (unsigned long)(a.remaining.mean_us() / 1000));
        }
        if (a.after.n) {
            KEYLAT_PRINTF("KEYLAT: key partial after an abort: BUSY n=%lu mean=%lu max=%lu ms\r\n", (unsigned long)a.after.n,
                          (unsigned long)(a.after.mean_us() / 1000), (unsigned long)(a.after.max_us / 1000));
        }
        KEYLAT_PRINTF("KEYLAT: e-paper recoveries (BUSY stuck / timed out) since reset: %lu\r\n",
                      (unsigned long)a.recoveries);
        const DisplayEpdW21::Tuning& t = d.epd.tuning();
        KEYLAT_PRINTF("KEYLAT: settings PRESSEDGE=%s PREEMPT=%s QUIET=%d SETTLEDLY=%d CLEANIDLE=%d ABORT=%d ATT LIVE=%s "
                       "STEADY=%d FORCE=%s KEYABORT=%s PERFULL=%d LUT=%d; injector %lu presses done, %lu left\r\n",
                       t.key_press_edge ? "ON" : "OFF", t.key_preempt ? "ON" : "OFF", t.quiet_ms, t.settle_delay_ms,
                       t.clean_idle_ms, (int)t.abort_mode, t.att_live ? "ON" : "OFF", t.att_threshold_cdeg,
                       t.att_force ? "ON" : "OFF", t.att_key_abort ? "ON" : "OFF", t.att_partials_per_full, t.att_lut,
                       (unsigned long)inject_.done, (unsigned long)inject_.left);
        return true;
#undef KEYLAT_PRINTF
    }
    if (strcasecmp(tok[0], "KEY") == 0 || strcasecmp(tok[0], "KEYS") == 0) {
        CONSOLE_PRINTF("[WINGLET_TEST] %s\r\n", command);
        using winglet_ui::ScreenId;
        const int scr = d.screens.current_screen();
        const bool forbidden = scr == (int)ScreenId::kSettings || scr == (int)ScreenId::kOptions ||
                               scr == (int)ScreenId::kGopts || scr == (int)ScreenId::kGclear ||
                               scr == (int)ScreenId::kGresult;
        if (strcasecmp(tok[0], "KEYS") == 0 && n > 1 && strcasecmp(tok[1], "STOP") == 0) {
            inject_.left = 0;
            CONSOLE_PRINTF("KEYS: stopped after %lu presses\r\n", (unsigned long)inject_.done);
            return true;
        }
        if (forbidden) {
            CONSOLE_PRINTF("KEY: refused on a settings / GNSS options screen (press BACK on the device first)\r\n");
            return true;
        }
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        if (strcasecmp(tok[0], "KEYS") == 0) {
            inject_.left = std::min<uint32_t>(arg(1, 100), 5000);
            inject_.done = 0;
            inject_.seed = arg(2, 1);
            inject_.gap_min_ms = std::max<uint32_t>(arg(3, 400), 50);
            inject_.gap_max_ms = std::max<uint32_t>(arg(4, 3000), inject_.gap_min_ms);
            inject_.next_ms = now_ms;
            CONSOLE_PRINTF("KEYS: %lu random UP/DOWN presses, gaps %lu-%lu ms, seed %lu\r\n", (unsigned long)inject_.left,
                           (unsigned long)inject_.gap_min_ms, (unsigned long)inject_.gap_max_ms, (unsigned long)inject_.seed);
            return true;
        }
        if (n < 2) {
            CONSOLE_PRINTF("KEY: KEY,<UP|DOWN|OK|BACK>[,hold ms]\r\n");
            return true;
        }
        uint8_t m = 0;
        if (strcasecmp(tok[1], "UP") == 0) m = 0x08;
        else if (strcasecmp(tok[1], "DOWN") == 0) m = 0x02;
        else if (strcasecmp(tok[1], "OK") == 0) m = 0x04;
        else if (strcasecmp(tok[1], "BACK") == 0) m = 0x01;
        uint32_t hold = std::min<uint32_t>(arg(2, 120), 3000);
        if (m == 0x04) {
            // OK only on a home screen or the Menu (opens a page; t-0572, to reach the attitude page) and short (a long
            // OK opens Options): never a settings change.
            if (scr != (int)d.screens.home_screen() && scr != (int)ScreenId::kMenu) {
                CONSOLE_PRINTF("KEY: OK refused: only on a home screen or the Menu\r\n");
                return true;
            }
            hold = std::min<uint32_t>(hold, 600);
        }
        if (!m || inject_.mask) {
            CONSOLE_PRINTF("KEY: %s\r\n", m ? "busy (a key is held)" : "unknown key");
            return true;
        }
        inject_.mask = m;
        inject_.until_ms = now_ms + hold;
        CONSOLE_PRINTF("KEY: %s held %lu ms\r\n", tok[1], (unsigned long)hold);
        return true;
    }
    return false;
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
