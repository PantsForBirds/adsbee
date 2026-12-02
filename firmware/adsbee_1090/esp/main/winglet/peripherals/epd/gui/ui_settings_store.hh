#ifndef UI_SETTINGS_STORE_HH_
#define UI_SETTINGS_STORE_HH_

#include <cstddef>

#include "ui_model.hh"
#include "ui_shell.hh"

// Remembered UI settings (SPEC §8.1, BUILD_SPEC §8): the Settings / Options pages survive power cycles.
//
//   ui_mode, ui_aux, ui_buzzer, ui_light, ui_altband, ui_range   NVS strings (namespace "winglet_ui") holding the
//                                                               setting's stored value ("COCKPIT", "+-2000FT", "10NM"),
//                                                               so a reordered value list never changes a setting
//   Wi-Fi                                                       the existing wifi_ap_enabled (RP2040 settings, EEPROM)
//
// Pure C++ over two small interfaces, so the host test (tools/test_ui_settings.cpp) runs it with fakes; the ESP-IDF
// implementations (NvsKvStore, Rp2040WifiAp) are compiled only on the device.

namespace winglet_ui {

// Key/value strings (NVS on the device).
class KvStore {
   public:
    virtual ~KvStore() = default;
    virtual bool GetStr(const char* key, char* out, size_t len) = 0;  // false: missing / unreadable
    virtual bool SetStr(const char* key, const char* value) = 0;
    virtual bool Commit() = 0;
};

// The Wi-Fi access point switch, owned elsewhere (the RP2040's settings on the device).
class WifiApSetting {
   public:
    virtual ~WifiApSetting() = default;
    virtual bool Get(bool* on) = 0;  // false: unknown (keep the default)
    virtual void Set(bool on) = 0;   // remembered by its owner
};

class UiSettingsStore : public SettingsStore {
   public:
    // Either may be null (that part is not remembered).
    UiSettingsStore(KvStore* kv, WifiApSetting* wifi) : kv_(kv), wifi_(wifi) {}
    // Unknown or missing values keep their defaults. True when at least one value was read.
    bool Load(Settings& s) override;
    // Writes only the values that changed since the last Load / Save (flash wear; Wi-Fi restarts only when toggled).
    void Save(const Settings& s) override;

   private:
    KvStore* kv_;
    WifiApSetting* wifi_;
    Settings last_;
};

// NVS key of a setting ("ui_mode"); nullptr for Wi-Fi (not in NVS).
const char* NvsKeyOf(SettingId id, char* buf, size_t len);

// ---- front light (SPEC §8.3) ---------------------------------------------------------------------------
// Auto follows the ambient light with the existing hump curve (DisplayEpdW21::SetFrontLightForAmbient: dim in the
// dark, peak at mid ambient, off in a bright room); Min .. Max are fixed levels.
struct FrontLightCurve {  // defaults = DisplayEpdW21::Config front_light_*
    float peak_level = 0.45f, off_level = 0.75f, dark_bright = 0.15f, peak_bright = 0.6f;
};
constexpr float kFrontLightFixed[5] = {0.05f, 0.15f, 0.35f, 0.6f, 1.0f};  // Min, Low, Mid, High, Max (R on hardware)
// ambient_level: normalised 0 (dark) .. 1 (bright), Ltr329::GetAmbientLevel(). Returns 0 (off) .. 1 (full) for
// DisplayEpdW21::SetFrontLight().
float FrontLightLevel(const Settings& s, float ambient_level, const FrontLightCurve& curve = FrontLightCurve());

#ifdef ESP_PLATFORM
// NVS namespace "winglet_ui" (nvs_flash_init() is done by CommsManager::Init()).
class NvsKvStore : public KvStore {
   public:
    bool GetStr(const char* key, char* out, size_t len) override;
    bool SetStr(const char* key, const char* value) override;
    bool Commit() override;
    ~NvsKvStore() override;

   private:
    bool Open();
    uint32_t handle_ = 0;
    bool open_ = false;
};
// wifi_ap_enabled through the RP2040, as the web console does: AT+WIFI_AP=<0|1> then AT+SETTINGS=SAVE (the RP2040
// saves to EEPROM and syncs the settings back; SettingsManager::Apply() restarts the access point).
class Rp2040WifiAp : public WifiApSetting {
   public:
    bool Get(bool* on) override;
    void Set(bool on) override;
};
// The UI's device actions through the RP2040 console, the same path: AT+GNSS_CLEAR_ASSIST=<id> (t-0533).
class Rp2040DeviceActions : public DeviceActions {
   public:
    void GnssClearAssist(uint8_t id) override;
};
#endif

}  // namespace winglet_ui

#endif  // UI_SETTINGS_STORE_HH_
