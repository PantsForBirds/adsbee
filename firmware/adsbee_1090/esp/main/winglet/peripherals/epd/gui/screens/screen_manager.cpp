#include "screen_manager.hh"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <new>
#include <variant>

#include "aircraft_dictionary.hh"
#include "bq27427.hh"
#include "comms.hh"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "geo_utils.hh"
#include "hal.hh"
#include "ltr_329.hh"
#include "mp2722.hh"
#include "object_dictionary.hh"
#include "settings.hh"
#include "sensor_fusion.hh"
#include "spa06_003.hh"

namespace winglet_ui {

static_assert(kUiMaxTraffic >= AircraftDictionary::kMaxNumAircraft, "UiFrame traffic storage must hold the whole dictionary");

// Big buffers go to PSRAM only: the WiFi driver needs the internal DMA-capable RAM (t-0455).
template <typename T>
static T* NewInPsram(size_t n = 1) {
    void* p = heap_caps_calloc(n, sizeof(T), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!p) return nullptr;
    T* t = static_cast<T*>(p);
    for (size_t i = 0; i < n; i++) new (&t[i]) T();
    return t;
}

ScreenManager::~ScreenManager() {
    if (shell_) { shell_->~Shell(); heap_caps_free(shell_); }
    if (work_) heap_caps_free(work_);
    if (traffic_) heap_caps_free(traffic_);
}

bool ScreenManager::Init(SettingsStore* store, DeviceActions* actions) {
    work_ = NewInPsram<UiWork>();
    traffic_ = NewInPsram<UiTraffic>(kUiMaxTraffic);
    void* sh = heap_caps_calloc(1, sizeof(Shell), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!work_ || !traffic_ || !sh) {
        ESP_LOGE("ScreenManager", "PSRAM allocation failed (work %u B, traffic %u B, shell %u B): UI disabled",
                 (unsigned)sizeof(UiWork), (unsigned)(sizeof(UiTraffic) * kUiMaxTraffic), (unsigned)sizeof(Shell));
        if (sh) heap_caps_free(sh);
        return false;
    }
    shell_ = new (sh) Shell(*work_, store, actions);
    // GNSS clear-assist-data request ids start at random: a result the RP2040 still holds from before this boot never
    // matches the first request (t-0533)
    shell_->state().gnss_clear_id = (uint8_t)(esp_random() % 255);
    frame_.traffic = traffic_;
    ESP_LOGI("ScreenManager", "UI storage in PSRAM: work %u B, traffic %u B, shell %u B", (unsigned)sizeof(UiWork),
             (unsigned)(sizeof(UiTraffic) * kUiMaxTraffic), (unsigned)sizeof(Shell));
    return true;
}

bool ScreenManager::HandleKeys(ButtonDebouncer& keys, bool press_edge, Shell::KeyFires* fires, bool preempt) {
    if (fires) *fires = Shell::KeyFires{};
    if (!shell_ || !have_frame_) return false;
    // Expander B bits: bit3 Up, bit2 OK, bit1 Down, bit0 Back (active low).
    return shell_->OnKeys(keys, press_edge, fires, preempt);
}

static void CopyCallsign(char* dst, size_t n, const char* cs) {
    // the dictionary's placeholder is "?"; trailing spaces are trimmed by CallsignOf()
    if (!cs || !std::strcmp(cs, "?")) { dst[0] = 0; return; }
    snprintf(dst, n, "%s", cs);
}

static double AWBToDeg(uint32_t awb) { return AWBToDegE7(awb) * 1e-7; }

// GNSS UTC time of day from the RP2040 status as seconds on a running day count (the status has no date), 0 before the
// first GNSS time. The clock and the history buckets only use the time of day.
static uint32_t GnssUtcSeconds(const ObjectDictionary::RP2040DeviceStatus& st) {
    static constexpr uint32_t kSecondsPerDay = 86400;
    static uint32_t day = 20000;  // Any day: 2024-10-04.
    static uint32_t last_s_of_day = 0;
    if (!st.gnss_utc_time_valid) return 0;
    const uint32_t s_of_day = (st.gnss_utc_hour * 60u + st.gnss_utc_minute) * 60u + st.gnss_utc_second;
    if (s_of_day + kSecondsPerDay / 2 < last_s_of_day) day++;  // Past midnight.
    last_s_of_day = s_of_day;
    return day * kSecondsPerDay + s_of_day;
}

template <typename A>
static void FillTraffic(UiTraffic& t, const A& a, TrafficSrc src, uint32_t rx_now_ms) {
    t = UiTraffic();
    t.uid = a.GetUID();
    snprintf(t.hex, sizeof t.hex, "%06x", (unsigned)(a.icao_address & 0xFFFFFFu));
    CopyCallsign(t.callsign, sizeof t.callsign, a.callsign);
    if (a.squawk != ADSBTypes::kSquawkCodeNotYetReceived) snprintf(t.squawk, sizeof t.squawk, "%04u", (unsigned)(a.squawk % 10000u));
    t.src = src;
    if (a.HasBitFlag(A::kBitFlagPositionValid)) { t.lat_deg = AWBToDeg(a.latitude_awb); t.lon_deg = AWBToDeg(a.longitude_awb); }
    if (a.HasBitFlag(A::kBitFlagDirectionValid)) t.direction_deg = a.direction_deg;
    if (a.HasBitFlag(A::kBitFlagBaroAltitudeValid)) t.baro_alt_ft = a.baro_altitude_ft;
    if (a.HasBitFlag(A::kBitFlagGNSSAltitudeValid)) t.gnss_alt_ft = a.gnss_altitude_ft;
    if (a.HasBitFlag(A::kBitFlagHorizontalSpeedValid)) t.speed_kts = a.speed_kts;
    if (a.HasBitFlag(A::kBitFlagBaroVerticalRateValid)) t.vrate_fpm = a.baro_vertical_rate_fpm;
    else if (a.HasBitFlag(A::kBitFlagGNSSVerticalRateValid)) t.vrate_fpm = a.gnss_vertical_rate_fpm;
    t.airborne = a.HasBitFlag(A::kBitFlagIsAirborne);
    // The ESP32's own dictionary stamps each message with its get_time_since_boot_ms() on ingest.
    t.age_s = AgeSeconds(rx_now_ms, a.last_message_timestamp_ms);
    t.last_update_ms = a.last_track_update_timestamp_ms;  // only its changes matter (positions per second)
}

void ScreenManager::BuildFrame(const UiSources& src) {
    UiFrame& f = frame_;
    const auto& m = *static_cast<const AircraftDictionary::Metrics*>(src.rx_metrics);
    const auto& st = *static_cast<const ObjectDictionary::RP2040DeviceStatus*>(src.rp2040_status);
    f.seq++;
    // UTC from the GNSS (forwarded by the RP2040 in its status), anchored to now_ms. Before the first GNSS time the
    // model runs on uptime seconds and the clock shows "--:--" (time_valid = false).
    utc_.Note(GnssUtcSeconds(st), src.now_ms);
    f.t_unix = utc_.TUnix(src.now_ms);
    f.time_valid = utc_.Valid();
    f.fixed = st.rx_position.source == SettingsManager::RxPosition::kPositionSourceFixed;
    // ownship
    f.ownship = UiFrame::Ownship();
    f.ownship.valid = st.rx_position_available;
    if (st.rx_position_available) {
        f.ownship.lat_deg = AWBToDeg(st.rx_position.latitude_awb);
        f.ownship.lon_deg = AWBToDeg(st.rx_position.longitude_awb);
        f.ownship.baro_alt_ft = st.rx_position.baro_altitude_ft;
        f.ownship.gnss_alt_ft = st.rx_position.gnss_altitude_ft;
        f.ownship.track_deg = st.rx_position.heading_deg;
        f.ownship.gs_kts = st.gnss_fix_valid ? st.gnss_speed_kts : st.rx_position.speed_kts;
    }
    // ownship on-ground: not known on the device; the model's "we are flying" = GS > 40 kt (BUILD_SPEC §9)
    f.gnss.fix = st.gnss_fix_valid;
    f.gnss.num_sats = st.gnss_num_satellites;
    f.gnss.hdop = (st.gnss_fix_valid && st.gnss_hdop_hundredths > 0) ? st.gnss_hdop_hundredths / 100.0 : 99;
    f.gnss_diag.valid = src.gnss_diag != nullptr;
    f.gnss_diag.age_s = src.gnss_diag != nullptr ? src.gnss_diag_age_s : kNull;
    if (src.gnss_diag != nullptr) f.gnss_diag.d = *src.gnss_diag;
    f.gnss_diag.setting = !settings_manager.settings.gnss_enabled ? UiFrame::GnssDiagFrame::Setting::kOff
                          : settings_manager.settings.gnss_receiver_type != SettingsManager::kGNSSReceiverUBXMIA
                              ? UiFrame::GnssDiagFrame::Setting::kOther
                              : UiFrame::GnssDiagFrame::Setting::kUblox;
    // traffic (message ages on the dictionary's clock, which is not src.now_ms)
    const uint32_t rx_now_ms = get_time_since_boot_ms();
    int n = 0;
    for (const auto& itr : src.dict.dict) {
        if (n >= kUiMaxTraffic) break;
        if (const ModeSAircraft* a = std::get_if<ModeSAircraft>(&itr.second)) {
            FillTraffic(traffic_[n++], *a, TrafficSrc::kModeS, rx_now_ms);
            rx_age_.Note(a->last_message_timestamp_ms);
        } else if (const UATAircraft* u = std::get_if<UATAircraft>(&itr.second)) {
            FillTraffic(traffic_[n++], *u, TrafficSrc::kUat, rx_now_ms);
            rx_age_.Note(u->last_message_timestamp_ms);
        }
    }
    f.traffic = traffic_;
    f.num_traffic = n;
    f.traffic_metrics = UiFrame::TrafficMetrics();
    f.traffic_metrics.num_mode_s_aircraft = src.dict.metrics.num_mode_s_aircraft;
    f.traffic_metrics.num_uat_aircraft = src.dict.metrics.num_uat_aircraft;
    // Message rates per second (1 s windows), as the web metrics combine them (adsbee_server.cpp): 1090 from the
    // ESP32's own dictionary (it decodes the packets), UAT from the RP2040's metrics. Positions per second: the UI
    // counts position updates itself (last_update_ms changes).
    f.traffic_metrics.valid_extended_squitter_frames = src.dict.metrics.valid_extended_squitter_frames;
    f.traffic_metrics.valid_uat_adsb_frames = m.valid_uat_adsb_frames;
    f.traffic_metrics.valid_uat_uplink_frames = m.valid_uat_uplink_frames;
    // AHRS
    FillAhrs(src.fusion);
    // power
    f.charger.power_good = src.mp.IsPowerGood();
    const auto cs = src.mp.GetChargeStatus();
    f.charger.charge_status = cs == Mp2722::ChargeStatus::kDone ? ChargeStatus::kDone
                              : cs == Mp2722::ChargeStatus::kNotCharging ? ChargeStatus::kNotCharging : ChargeStatus::kFast;
    // PoE: the firmware has no PoE signal (no driver or GPIO for one), and "Ethernet up + external power" can't tell
    // PoE from USB: USB / battery only (BUILD_SPEC §9 fallback). A board with a PoE signal would set kPoe here.
    f.power_source = src.mp.IsPowerGood() ? PowerSource::kUsb : PowerSource::kBattery;
    f.battery.soc_pct = src.bq.IsDataValid() ? src.bq.GetStateOfChargePct() : 0;
    const int32_t tte = src.bq.GetTimeToEmptyMinutes();
    f.battery.time_to_empty_min = (src.bq.IsDataValid() && tte >= 0 && f.power_source == PowerSource::kBattery) ? tte : -1;
    f.battery.remaining_mah = src.bq.IsDataValid() ? src.bq.GetRemainingCapacityMah() : kNull;
    f.battery.avg_current_ma = src.bq.IsDataValid() ? src.bq.GetAverageCurrentMa() : kNull;
    f.battery.avg_power_mw = src.bq.IsDataValid() ? src.bq.GetAveragePowerMw() : kNull;
    // sensors
    f.baro.pressure_hpa = src.spl.GetPressureHpa();
    f.baro.temp_c = src.spl.GetTemperatureCelsius();
    f.ambient_lux = src.ltr.IsDataValid() ? src.ltr.GetLux() : kNull;
    // network
    f.wifi.sta_has_ip = src.comms.WiFiStationHasIP();
    f.wifi.up = src.comms.WiFiStationHasIP() || src.comms.WiFiAccessPointHasClients();
    snprintf(f.wifi.ip, sizeof f.wifi.ip, "%s", src.comms.WiFiStationHasIP() ? src.comms.wifi_sta_ip : "");
    f.ethernet.has_ip = src.comms.EthernetHasIP();
    snprintf(f.ethernet.ip, sizeof f.ethernet.ip, "%s", src.comms.EthernetHasIP() ? src.comms.ethernet_ip : "");
    // EFB apps: GDL90 goes out as UDP to every station on the access point (no subscription, nothing to count), so
    // the stations stand in for the apps (BUILD_SPEC §9: accepted proxy).
    f.efb_gdl90_clients = src.comms.GetNumWiFiClients();
    // Feeds: the active ones (first kUiMaxFeeds), short name from the URI, connected = the feed socket is up.
    f.num_feeds = 0;
    for (uint16_t i = 0; i < SettingsManager::Settings::kMaxNumFeeds && f.num_feeds < kUiMaxFeeds; i++) {
        if (!settings_manager.settings.feed_is_active[i] || !settings_manager.settings.feed_uris[i][0]) continue;
        UiFeed& feed = f.feeds[f.num_feeds++];
        FeedNameFromUri(settings_manager.settings.feed_uris[i], feed.name, sizeof feed.name);
        feed.connected = src.comms.FeedIsConnected(i);
    }
    // system
    f.system.sd_mounted = src.sd_mounted;
    snprintf(f.system.fw_version, sizeof f.system.fw_version, "%u.%u.%u-rc%u", ObjectDictionary::kFirmwareVersionMajor,
             ObjectDictionary::kFirmwareVersionMinor, ObjectDictionary::kFirmwareVersionPatch,
             ObjectDictionary::kFirmwareVersionReleaseCandidate);
    snprintf(f.system.board_rev, sizeof f.system.board_rev, "%c", src.board_rev_letter);
    f.system.uptime_s = src.now_ms / 1000;
    f.system.rx_last_msg_age_s = rx_age_.AgeS(rx_now_ms);  // null until a message was ever heard
}

void ScreenManager::FillAhrs(const SensorFusion& fusion) {
    UiFrame& f = frame_;
    f.ahrs.valid = fusion.IsAttitudeValid();
    f.ahrs.pitch_deg = fusion.GetPitchDeg();
    f.ahrs.roll_deg = fusion.GetRollDeg();
    f.ahrs.heading_deg = fusion.GetHeadingDeg();
    f.ahrs.turn_rate_dps = std::isnan(fusion.GetTurnRateDps()) ? kNull : fusion.GetTurnRateDps();
    f.ahrs.g_load = std::isnan(fusion.GetGLoad()) ? 1 : fusion.GetGLoad();
    f.ahrs.invalid_reason = fusion.IsValid() ? fusion.GetAhrsStatus().invalid_reason : 0;
    f.ahrs.invalid_left_s = fusion.GetAhrsStatus().invalid_left_s;
    if (ahrs_test_) {
        f.ahrs.valid = true;
        f.ahrs.pitch_deg = test_pitch_;
        f.ahrs.roll_deg = test_roll_;
    }
}

void ScreenManager::RefreshAhrs(const SensorFusion& fusion) {
    if (have_frame_) FillAhrs(fusion);
}

bool ScreenManager::Update(const UiSources& src) {
    if (!shell_) return false;
    if (have_frame_ && src.now_ms - last_update_ms_ < kUpdateMs) return false;
    last_update_ms_ = src.now_ms;
    BuildFrame(src);
    have_frame_ = true;
    shell_->Update(frame_);
    return shell_->TakeUrgent();
}

void ScreenManager::Draw(Canvas& c) {
    if (!shell_ || !have_frame_) return;
    shell_->Render(c, frame_);
}

int ScreenManager::range_nm() const { return shell_ ? kRangesNm[shell_->state().range_i] : 10; }

LedState ScreenManager::Leds(bool phase) const {
    if (!shell_ || !have_frame_) {
        LedState L{};
        for (auto& p : L.ports) p = LedColor::kOff;
        for (auto& b : L.buttons) b = LedColor::kOff;
        L.worst = Level::kOk;
        return L;
    }
    return shell_->Leds(phase);
}

}  // namespace winglet_ui
