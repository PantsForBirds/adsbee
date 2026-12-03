#pragma once

#include <stdint.h>

#include "object_dictionary.hh"  // GnssDiag, ObjectDictionary::GnssDiagRx

#include "peripherals/aht20.hh"
#include "peripherals/bq27427.hh"
#include "peripherals/buzzer.hh"
#include "peripherals/co_sensor.hh"
#include "peripherals/epd/epaper_display/Display_EPD_W21_spi.hh"
#include "peripherals/epd/gui/key_latency.hh"
#include "peripherals/epd/gui/screens/screen_manager.hh"
#include "peripherals/epd/gui/ui_input.hh"
#include "peripherals/epd/gui/ui_settings_store.hh"
#include "peripherals/fxl6408.hh"
#include "peripherals/lsm6dsv.hh"
#include "peripherals/ltr_329.hh"
#include "peripherals/mmc5603.hh"
#include "peripherals/mp2722.hh"
#include "peripherals/sd_card.hh"
#include "peripherals/sensor_fusion.hh"
#include "peripherals/spa06_003.hh"
#include "peripherals/terrain/terrain_loader.hh"
#include "peripherals/winglet_board.hh"
#include "peripherals/winglet_leds.hh"
#include "peripherals/winglet_self_test.hh"

/**
 * ADSBee Winglet peripherals, e-paper UI and AHRS. Winglet::Start() (winglet.hh) allocates the one instance in PSRAM on
 * a Winglet only, calls Init() after adsbee_server.Init() and Update() from the main loop, every 10 ms.
 */
class WingletApp {
   public:
    /**
     * Brings up the peripherals and the UI, and creates the AT+WINGLET_TEST request queue.
     * @param[in] part_rev Revision letter of the part code: selects the Rev A / Rev B wiring (winglet_board.hh).
     */
    void Init(char part_rev);

    // Polls the sensors, runs the AHRS, the keys, the LEDs and the e-paper refresh.
    void Update();

   private:
    struct Devices;
    // Prints a one-line dump of every sensor's latest reading (2 Hz, bring-up visibility).
    static void LogSensorReadout(uint32_t sps, const Devices& d);

    // The peripherals, built in place by Init() once the board revision is known.
    struct Devices {
        explicit Devices(const WingletBoardConfig& board);

        const WingletBoardConfig& board;
        Fxl6408 gpio_a;
        Fxl6408 gpio_b;
        Ltr329 ltr;
        Aht20 aht;
        Spl06003 spl;
        Lsm6dsv imu;
        Mmc5603 mmc;
        Mp2722 mp;
        Bq27427 bq;
        CoSensor co;
        Buzzer buzzer;
        DisplayEpdW21 epd;
        WingletLeds leds;
        SensorFusion fusion;
        SdCard sd;
        WingletSelfTest self_test;
        winglet_terrain::TerrainLoader terrain;
        winglet_ui::NvsKvStore ui_nvs;          // UI settings in NVS (ui_* keys)
        winglet_ui::Rp2040WifiAp ui_wifi;       // Wi-Fi setting: the RP2040's wifi_ap_enabled
        winglet_ui::UiSettingsStore ui_store;   // the two above, for the settings screen
        winglet_ui::Rp2040DeviceActions ui_actions;  // the UI's requests to the RP2040 (GNSS clear assist data)
        winglet_ui::ScreenManager screens;
        winglet_ui::ButtonDebouncer nav_keys;   // debounced keys for screen navigation (+ long-press events)
        winglet_ui::RefreshPolicy epd_refresh;  // dirty check, ~1 Hz content cap, settle passes, periodic full
        bool epd_ok = false;                    // false: no EPD framebuffer, never push frames
    };
    alignas(Devices) uint8_t devices_storage_[sizeof(Devices)];
    Devices* d_ = nullptr;  // Set by Init().

    uint32_t sample_accumulator_ = 0;
    uint32_t current_sps_ = 0;
    int64_t last_sps_update_us_ = 0;
    int64_t last_log_us_ = 0;
    // e-paper recovery (t-0532): BUSY high since (0 = not busy), last Recover() (0 = never).
    uint32_t epd_busy_since_ms_ = 0;
    uint32_t epd_recover_ms_ = 0;
    // A key/Warning frame drawn while the EPD was busy, pushed when it is idle (kNone: none; see Update()).
    winglet_ui::RefreshKind epd_ahead_ = winglet_ui::RefreshKind::kNone;
    // The e-paper A/B style last seen (AT+WINGLET_TEST=EPD,STYLE; t-0543).
    epd::Style epd_style_ = epd::Style::kFix;
    uint32_t epd_restage_seq_ = 0;  // DisplayEpdW21::restage_seq() seen (t-0550: a FULL/AFTERFULL change re-stages)

    // Key latency (t-0560): the instrument (AT+WINGLET_TEST=KEYLAT), whether the running EPD update carries a key
    // frame, and the synthetic key injector (AT+WINGLET_TEST=KEY / KEYS).
    bool HandleKeyTest(const char* command);  // KEYLAT / KEY / KEYS; false: not one of them
    winglet_ui::PanelState PanelStateNow() const;
    void RefreshLiveAttitude(uint32_t now_ms);
    winglet_ui::KeyLatency keylat_;
    bool epd_running_key_ = false;     // the update running now (or last) was a key / urgent frame
    bool epd_key_outstanding_ = false; // a key frame was pushed and its BUSY end is not seen yet
    uint8_t press_from_[4] = {0xFF, 0xFF, 0xFF, 0xFF};  // screen at each key's last press edge (KEYLAT long labels)
    // Live attitude page (t-0572)
    winglet_ui::LiveAttitude live_att_;
    bool epd_running_live_ = false;    // the update running now is a live attitude partial (a key may abort it)
    winglet_ui::RefreshKind live_ahead_ = winglet_ui::RefreshKind::kNone;  // live frame drawn ahead, pushed at idle
    uint32_t live_push_ms_ = 0;
    uint32_t att_sample_ms_ = 0;       // fusion time of the attitude sample drawn last
    uint64_t last_fused_us_ = 0;       // KEYLAT: the fused attitude's sample time last seen        // when the running live partial was pushed
    uint32_t att_draw_ms_ = 50;        // last attitude draw time (ms), for the draw-ahead start
    bool att_lut_on_ = false;          // ATT,LUT applied to the driver while the page is shown
    int att_saved_lut_ = -1;
    uint8_t att_saved_lut_frames_ = 0;
    bool epd_ahead_abort_tried_ = false;  // EXPERIMENTAL abort already tried for the frame drawn ahead
    struct KeyInjector {
        uint8_t mask = 0;          // debouncer bits held down now (active-high here)
        uint32_t until_ms = 0;     // release time of the held key
        uint32_t left = 0;         // KEYS: presses still to do
        uint32_t next_ms = 0;      // KEYS: next press
        uint32_t seed = 1;
        uint32_t gap_min_ms = 400, gap_max_ms = 3000;
        uint32_t done = 0;
    } inject_;

    // GNSS diagnostics from the RP2040 (kAddrGnssDiag), asked for once a second by UpdateGnssDiag().
    void UpdateGnssDiag(int64_t now_us);
    ObjectDictionary::GnssDiagRx gnss_diag_rx_;  // the SPI receive side writes here (object_dictionary.gnss_diag_rx)
    GnssDiag gnss_diag_;                         // the latest complete block, for the UI
    uint32_t gnss_diag_seen_ = 0;                // gnss_diag_rx_.num_received when gnss_diag_ was copied
    int64_t gnss_diag_rx_us_ = 0;                // when gnss_diag_ was copied (0 = never)
    int64_t gnss_diag_request_us_ = 0;           // last request
    volatile bool gnss_diag_pending_ = false;    // a request is queued and not answered yet
};
