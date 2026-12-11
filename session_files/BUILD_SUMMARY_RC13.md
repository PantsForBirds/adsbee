# ADSBee Firmware RC13 Build Summary (Updated)

**Build Date:** 2024-12-11  
**Build Status:** ✅ SUCCESS  
**Version:** 0.11.0-rc13  
**Combined Firmware File:** `combined_0.11.0-rc13.uf2` (5.28 MB)

---

## Changes in RC13 (from RC12)

### 1. WiFi ENOMEM Logging Fix
**File:** `firmware/adsbee_1090/esp/main/comms/comms_wifi.cpp` (line 288)

**Issue:** Skydemon was intermittently losing traffic display due to logging-induced buffer cascade:
- ENOMEM error occurs (expected behavior, WiFi buffer full)
- Error is logged to console
- Console message sent over WiFi
- WiFi buffer fills more, triggering more ENOMEMs
- Logging continues, creating a feedback loop

**Solution:** Suppressed ENOMEM logging since:
- Error is expected and handled gracefully
- Logging itself was causing the cascade
- No user-visible impact (error already managed internally)

**Result:** Console stays clean, WiFi buffer has capacity for traffic data

---

### 2. GDL90 Transmission Disable Feature
**File:** `firmware/adsbee_1090/pico/application/comms/at/comms_at.cc` (lines 547-556)

**Feature:** `AT+GDL90_INTERVAL=0` now completely disables GDL90 transmission

**Changes:**
- Modified validation to allow `0` value (previously minimum was 100ms)
- Valid range: `0` (disabled) or `100-3000` ms in 100ms steps
- Setting to `0` bypasses `ReportGDL90()` scheduling entirely

**Use Case:** Diagnostic isolation - allows testing WiFi issues without GDL90 traffic

---

### 3. Ownship Callsign Change
**Files:** 
- `firmware/common/comms/gdl90/gdl90_utils.cpp` (lines 254, 652)

**Change:** Ownship callsign changed from "ADSBEE  " to "EZADSB  "

**Impact:** Callsign now appears in Skydemon's map display as "EZADSB" instead of "ADSBEE"

---

### 4. Web Interface Simplification
**Files:**
- `firmware/adsbee_1090/esp/main/server/web/firmware_release.js`

**Changes:**
- Removed GitHub link from web interface
- Disabled automatic version checking from remote service
- Removed version comparison logic (allows rollbacks)
- Simplified error messages
- Firmware info and OTA upload are now the only options shown

**Benefits:**
- Standalone operation (no external service dependency)
- Allows rolling back to any firmware version
- Cleaner UI focused on local OTA upload
- No version restrictions or compatibility checks

---

### 5. Version Increment
**File:** `firmware/common/coprocessor/object_dictionary.cpp` (line 33)

**Change:** `kFirmwareVersionReleaseCandidate` incremented from 12 to 13

**Purpose:** Tracks firmware version as reported by `AT+DEVICE_INFO?` command and device settings

---

## Build Artifacts

### Firmware Files
| Component | File | Size | Hash (Updated) |
|-----------|------|------|---|
| ESP32-S3 | `adsbee_esp.bin` | 1.65 MB | `0x48F3C5B8` |
| TI CC1312 | `sub_ghz_radio.bin` | 0.34 MB | `0xDA651DA3` |
| RP2040 Pico | `combined.uf2` | 5.28 MB | `0x783E49EF` |

### Complete Combined Image
- **File:** `combined_0.11.0-rc13.uf2`
- **Size:** 5.28 MB
- **Location:** `C:\Users\erwin\adsbee_PA\combined_0.11.0-rc13.uf2`
- **Flashing:** Use `.uf2` format (hold Pico BOOTSEL button, drag & drop to RPi-RP2040 drive)

### OTA Update Files
- `adsbee_1090-0.11.0-rc13.ota` (partition 0)
- `adsbee_1090-0.11.0-rc13.ota` (partition 1)
- Used for wireless firmware updates via web interface

---

## Firmware Hashes (Verification)

```
CCFG_CC1312=0x6BF362A8
FIRMWARE_ESP32=0x48F3C5B8  (updated with web UI changes)
FIRMWARE_CC1312=0xDA651DA3

FIRMWARE=0x848F893B
FIRMWARE_RP2040=0x783E49EF (UF2 image, partition 0, 2726144 Bytes)

FIRMWARE=0xFB9ADCFB
FIRMWARE_RP2040=0x960475BD (OTA image, partition 0, 2726172 Bytes)

FIRMWARE=0x5EC679D4
FIRMWARE_RP2040=0xFE5B9810 (OTA image, partition 1, 2726172 Bytes)
```

---

## Build Configuration

- **Build Mode:** Release (optimized for performance)
- **Platform Support:**
  - ESP32-S3 (WiFi, Bluetooth, GDL90 output)
  - TI CC1312 (1090 MHz receiver)
  - RP2040 Pico (ADS-B decoder, combined firmware delivery)

- **Dependencies:**
  - ESP-IDF v5.4.4
  - ARM EABI toolchain
  - Pico SDK

---

## Web Interface Changes

### Before RC13
- Automatic update checking from remote service
- GitHub links for firmware downloads
- Version comparison preventing downgrades
- Dependency on external firmware service

### After RC13
- **Firmware Info Only:** Shows current version and device details
- **OTA Upload:** Simple file upload for any firmware version
- **Rollback Support:** No version restrictions - upload any .ota file
- **Standalone:** No external dependencies or remote service calls
- **Simplified UI:** Removed GitHub links and version checking code

### How to Update Firmware (RC13 and later)

1. **Via Web Interface:**
   - Visit http://adsbee.local/settings
   - Click "Upload Firmware" button
   - Select `.ota` file from your computer
   - Confirm upload and wait for reboot

2. **Via USB (RP2040 Bootloader):**
   - Hold BOOTSEL button while inserting USB
   - Wait for "RPI-RP2040" drive to appear
   - Drag `.uf2` file to the drive
   - Device reboots automatically

---

## Testing Recommendations

1. **Verify WiFi Stability:** Monitor web console for ENOMEM messages (should be absent)
2. **Test GDL90 Disable:** Set `AT+GDL90_INTERVAL=0` and verify no GDL90 traffic
3. **Check Skydemon Display:** Confirm callsign shows as "EZADSB"
4. **Traffic Reception:** Verify aircraft display works with reduced logging overhead
5. **Firmware Rollback:** Test uploading an older .ota file to confirm rollback capability

---

## Known Issues / Notes

- **Versioning Issue (Fixed in RC13):**
  - RC12 was already deployed to devices
  - Version mismatch would cause devices to show stale firmware info
  - RC13 is properly incremented to reflect these changes

- **Previous Issue (RC12):**
  - Aggressive traffic filtering + ENOMEM logging caused Skydemon disconnects
  - Root cause identified as logging cascade, not traffic data congestion
  - Fix prioritizes WiFi buffer for actual traffic data

- **Web UI Independence:**
  - RC13 no longer contacts remote firmware service
  - OTA uploads work offline and without authentication
  - Rollback capability enabled for all versions

---

## Deployment

To flash this firmware:

```bash
# 1. Connect RP2040 Pico to computer via USB while holding BOOTSEL button
# 2. Wait for "RPI-RP2040" drive to appear
# 3. Copy combined_0.11.0-rc13.uf2 to the drive
# 4. Device reboots automatically
# 5. Verify via web interface: http://adsbee.local/settings -> Device Info shows "0.11.0-rc13"
```

---

**Build completed successfully with simplified web UI. Ready for deployment.** ✅
