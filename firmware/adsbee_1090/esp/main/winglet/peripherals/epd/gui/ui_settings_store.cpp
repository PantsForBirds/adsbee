// Remembered UI settings and the front-light level (t-0477). See ui_settings_store.hh.
#include "ui_settings_store.hh"

#include <algorithm>
#include <cstdio>
#include <cstring>

#ifdef ESP_PLATFORM
#include "esp32_health_monitor.hh"
#include "esp_log.h"
#include "nvs.h"
#include "object_dictionary.hh"
#include "settings.hh"
#endif

namespace winglet_ui {

const char* NvsKeyOf(SettingId id, char* buf, size_t len) {
    if (id == kSetWifi || id >= kNumSettings) return nullptr;
    snprintf(buf, len, "ui_%s", kSettings[id].id);
    return buf;
}

namespace {
constexpr uint8_t kWifiOn = 0, kWifiOff = 1;  // kSettings[kSetWifi].values: "ON", "OFF"
}

bool UiSettingsStore::Load(Settings& s) {
    bool any = false;
    if (kv_) {
        for (int i = 0; i < kNumSettings; i++) {
            char key[16], val[24];
            if (!NvsKeyOf((SettingId)i, key, sizeof key) || !kv_->GetStr(key, val, sizeof val)) continue;
            for (int j = 0; j < kSettings[i].num_values; j++)
                if (!std::strcmp(val, kSettings[i].values[j])) { s.v[i] = (uint8_t)j; any = true; break; }
        }
    }
    bool on;
    if (wifi_ && wifi_->Get(&on)) { s.v[kSetWifi] = on ? kWifiOn : kWifiOff; any = true; }
    last_ = s;
    return any;
}

void UiSettingsStore::Save(const Settings& s) {
    bool dirty = false;
    for (int i = 0; i < kNumSettings; i++) {
        if (s.v[i] == last_.v[i]) continue;
        char key[16];
        if (i == kSetWifi) {
            if (wifi_) wifi_->Set(s.v[i] == kWifiOn);
        } else if (kv_ && NvsKeyOf((SettingId)i, key, sizeof key)) {
            dirty |= kv_->SetStr(key, s.Value((SettingId)i));
        }
    }
    if (dirty) kv_->Commit();
    last_ = s;
}

float FrontLightLevel(const Settings& s, float ambient_level, const FrontLightCurve& c) {
    const int v = s.v[kSetLight];  // AUTO, MIN, LOW, MID, HIGH, MAX
    if (v > 0) return kFrontLightFixed[std::min(v - 1, 4)];
    // the hump curve of DisplayEpdW21::SetFrontLightForAmbient(), unchanged
    const float a = std::clamp(ambient_level, 0.0f, 1.0f);
    if (a <= c.peak_level) {
        const float t = std::clamp(a / c.peak_level, 0.0f, 1.0f);
        return c.dark_bright + (c.peak_bright - c.dark_bright) * t;
    }
    if (a < c.off_level) {
        const float t = (a - c.peak_level) / (c.off_level - c.peak_level);
        return c.peak_bright * (1.0f - t);
    }
    return 0.0f;
}

#ifdef ESP_PLATFORM
namespace {
constexpr const char* kTag = "ui_settings";
constexpr const char* kNvsNamespace = "winglet_ui";
}  // namespace

bool NvsKvStore::Open() {
    if (open_) return true;
    nvs_handle_t h;
    const esp_err_t err = nvs_open(kNvsNamespace, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "nvs_open(%s) failed: %s", kNvsNamespace, esp_err_to_name(err));
        return false;
    }
    handle_ = h;
    open_ = true;
    return true;
}
NvsKvStore::~NvsKvStore() {
    if (open_) nvs_close(handle_);
}
bool NvsKvStore::GetStr(const char* key, char* out, size_t len) {
    if (!Open()) return false;
    size_t n = len;
    return nvs_get_str(handle_, key, out, &n) == ESP_OK;
}
bool NvsKvStore::SetStr(const char* key, const char* value) {
    if (!Open()) return false;
    const esp_err_t err = nvs_set_str(handle_, key, value);
    if (err != ESP_OK) ESP_LOGW(kTag, "nvs_set_str(%s) failed: %s", key, esp_err_to_name(err));
    return err == ESP_OK;
}
bool NvsKvStore::Commit() {
    if (!Open()) return false;
    const esp_err_t err = nvs_commit(handle_);
    if (err != ESP_OK) ESP_LOGW(kTag, "nvs_commit failed: %s", esp_err_to_name(err));
    return err == ESP_OK;
}

bool Rp2040WifiAp::Get(bool* on) {
    *on = settings_manager.settings.core_network_settings.wifi_ap_enabled;
    return true;
}
// The same path as the web console (NetworkConsoleMessageReceivedCallback): characters into the console queue, all
// or nothing. @retval False if the queue had no room or its mutex stayed busy (nothing sent).
static bool SendToRp2040Console(const char* cmd, int n) {
    bool sent = false;
    // Bounded (t-0532): the SPI task holds this mutex only to copy a few bytes; if it is stuck, drop the request
    // (counted) instead of freezing the UI.
    if (xSemaphoreTake(object_dictionary.network_console_rx_queue_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        Esp32HealthMonitor::NoteTimeout(ESP32Health::kSiteConsoleMutex);
        return false;
    }
    if (object_dictionary.network_console_rx_queue.MaxNumElements() -
            object_dictionary.network_console_rx_queue.Length() >= (uint16_t)n) {
        for (int i = 0; i < n; i++) object_dictionary.network_console_rx_queue.Enqueue(cmd[i]);
        sent = true;
    }
    xSemaphoreGive(object_dictionary.network_console_rx_queue_mutex);
    return sent;
}

void Rp2040WifiAp::Set(bool on) {
    char cmd[48];
    const int n = snprintf(cmd, sizeof cmd, "AT+WIFI_AP=%d\r\nAT+SETTINGS=SAVE\r\n", on ? 1 : 0);
    if (!SendToRp2040Console(cmd, n)) ESP_LOGW(kTag, "console queue full/busy: Wi-Fi %s not sent", on ? "on" : "off");
}

void Rp2040DeviceActions::GnssClearAssist(uint8_t id) {
    // The answer comes back in the GnssDiag block (assist_clear_id == id); a lost request times out on the page.
    char cmd[32];
    const int n = snprintf(cmd, sizeof cmd, "AT+GNSS_CLEAR_ASSIST=%u\r\n", (unsigned)id);
    if (!SendToRp2040Console(cmd, n)) ESP_LOGW(kTag, "console queue full/busy: GNSS clear assist data not sent");
}
#endif

}  // namespace winglet_ui
