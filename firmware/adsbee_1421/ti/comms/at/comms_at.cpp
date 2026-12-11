#include <stdio.h>  // for printing

#include <cmath>     // for lroundf
#include <cstring>   // for strcat
#include <iostream>  // for AT command ingestion

#include "adsbee.hh"
#include "ccfg_bootloader_flash.hh"
#include "comms.hh"
#include "geo_utils.hh"
#include "gnss/gnss_at.hh"
#include "gnss_receiver.hh"
#include "mlat/mlat_clear_dma.hh"
#include "object_dictionary.hh"
#include "packet_decoder.hh"
#include "flash_utils.hh"
#include "led.hh"
#include "led_blink_args.hh"
#include "settings.hh"
#include "settings_hash.hh"
#include "sub_ghz_radio.hh"

/* clang-format off */
#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(inc/hw_types.h)
#include DeviceFamily_constructPath(inc/hw_memmap.h)
#include DeviceFamily_constructPath(inc/hw_fcfg1.h)
#include DeviceFamily_constructPath(inc/hw_aon_pmctl.h)  // t-1909 bench
#include DeviceFamily_constructPath(inc/hw_ccfg.h)        // t-1909 bench
/* clang-format on */

#ifdef HARDWARE_UNIT_TESTS
#include "hardware_unit_tests.hh"
#include "unit_conversions.hh"  // ParseDeciNm
#endif

// For mapping cpp_at_printf
#include <cstdarg>
// #include "printf.h" // for using custom printf defined in printf.h
#include <cstdio>  // for using regular printf

// This is intended to stop people from accidentally modifying serial number information on their device.
const uint32_t kDeviceInfoProgrammingPassword = 0xDEDBEEF;

/** stdio _write retarget — routes all printf/puts/etc. to the console interface **/
extern "C" int _write(int /*fd*/, const char* buf, int len) {
    comms_manager.iface_printf(SettingsManager::SerialInterface::kConsole, "%.*s", len, buf);
    return len;
}

/** CppAT Printf Override **/
int CppAT::cpp_at_printf(const char* format, ...) {
    va_list args;
    va_start(args, format);
    int ret = comms_manager.iface_vprintf(SettingsManager::SerialInterface::kConsole, format, args);
    va_end(args);

    return ret;
}

/** AT Command Callback Functions **/

CPP_AT_CALLBACK(CommsManager::ATBaudRateCallback) {
    switch (op) {
        case '?':
            // Prints "BAUD_RATE=CONSOLE,<baud>" and "BAUD_RATE=GNSS_UART,<baud>".
            CPP_AT_CMD_PRINTF("=%s,%lu",
                              SettingsManager::kSerialInterfaceStrs[SettingsManager::SerialInterface::kConsole],
                              (unsigned long)GetBaudRate());
            CPP_AT_CMD_PRINTF("=GNSS_UART,%lu", (unsigned long)settings_manager.settings.gnss_uart_baud_rate);
            CPP_AT_SILENT_SUCCESS();
            break;
        case '=': {
            if (!(CPP_AT_HAS_ARG(0) && CPP_AT_HAS_ARG(1))) {
                CPP_AT_ERROR("Requires two arguments: AT+BAUD_RATE=<CONSOLE|GNSS_UART>,<baud>.");
            }
            if (args[0].compare("GNSS_UART") == 0) {
                uint32_t gnss_baud;
                CPP_AT_TRY_ARG2NUM(1, gnss_baud);
                if (gnss_baud < SettingsManager::Settings::kMinGNSSUARTBaudrate ||
                    gnss_baud > SettingsManager::Settings::kMaxGNSSUARTBaudrate) {
                    CPP_AT_ERROR("GNSS_UART baud rate must be %lu-%lu.",
                                 (unsigned long)SettingsManager::Settings::kMinGNSSUARTBaudrate,
                                 (unsigned long)SettingsManager::Settings::kMaxGNSSUARTBaudrate);
                }
                settings_manager.settings.gnss_uart_baud_rate = gnss_baud;
                if (!gnss_receiver.ApplySettings()) {
                    CPP_AT_ERROR("Unable to set baud rate %lu on GNSS_UART.", (unsigned long)gnss_baud);
                }
                CPP_AT_SUCCESS();
            }
            if (args[0].compare(
                    SettingsManager::kSerialInterfaceStrs[SettingsManager::SerialInterface::kConsole]) != 0) {
                CPP_AT_ERROR("Invalid interface %s; must be CONSOLE or GNSS_UART.", args[0].data());
            }
            uint32_t baud;
            CPP_AT_TRY_ARG2NUM(1, baud);
            if (!IsAllowedBaudRate(baud)) {
                CPP_AT_ERROR("Baud %lu not supported: the console runs at %lu to %lu baud.", (unsigned long)baud,
                             (unsigned long)ConsoleBaud::kMin, (unsigned long)ConsoleBaud::kMax);
            }
            // All validation is done, so the command cannot fail: acknowledge at the OLD baud rate,
            // then switch. SetBaudRate() drains the TX line (including this OK) before reconfiguring,
            // so the host reads the acknowledgment intact and then reopens its port at the new rate. "UU"
            // follows at the new rate (console_autobaud.hh).
            // Note the inversion vs the ADSBee 1090, which reconfigures before printing OK — atomic on
            // the RP2040 UART, but not across TI's UART2 close/reopen.
            CPP_AT_PRINTF("OK\r\n");
            SetBaudRate(baud);
            CPP_AT_SILENT_SUCCESS();
            break;
        }
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATGNSSCallback) {
    auto& settings = settings_manager.settings;
    switch (op) {
        case '?':
            CPP_AT_CMD_PRINTF("=%d,%s,%d", settings.gnss_enabled,
                              SettingsManager::GNSSReceiverTypeToStr(settings.gnss_receiver_type), settings.gnss_notify);
            CPP_AT_SILENT_SUCCESS();
            break;
        case '=': {
            bool enabled, notify;
            SettingsManager::GNSSReceiverType type;
            if (const char* error =
                    ParseATGNSSArgs(args, num_args, settings.gnss_receiver_type, enabled, type, notify)) {
                CPP_AT_ERROR("%s", error);
            }
            const bool ok = gnss_receiver.Configure(enabled, type, settings.gnss_uart_baud_rate);
            settings.gnss_enabled = enabled && type != SettingsManager::kGNSSReceiverNone;
            settings.gnss_receiver_type = type;
            settings.gnss_notify = notify;
            if (!ok) CPP_AT_ERROR("GNSS receiver did not initialize successfully.");
            CPP_AT_SUCCESS();
            break;
        }
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATGNSSFixCallback) {
    if (op != '?') {
        CPP_AT_ERROR("Only AT+GNSS_FIX? is supported.");
    }
    char fields[kGNSSFixFieldsMaxLen];
    FormatGNSSFixFields(fields, sizeof(fields), gnss_receiver.HasValidFix(), gnss_receiver.fix(),
                        gnss_receiver.pps_count());
    // The last four fields are the 1090's GNSS time on the MLAT counter: no PPS fit on the m1421 yet.
    CPP_AT_CMD_PRINTF("=%s,0,0.000,0,0", fields);
    CPP_AT_SILENT_SUCCESS();
}

CPP_AT_CALLBACK(CommsManager::ATDeviceInfoCallback) {
    switch (op) {
        case '?': {
            SettingsManager::DeviceInfo device_info;
            if (!settings_manager.GetDeviceInfo(device_info)) {
                CPP_AT_ERROR("Error while retrieving device info.");
            }
            device_info.part_code[SettingsManager::DeviceInfo::kPartCodeLen] =
                '\0';  // Use caution in case part code is invalid.
            CPP_AT_PRINTF("Part Code: %s\r\n", device_info.part_code);
            // Get 8-byte unique ID from CC1314R10 FCFG1 IEEE 802.15.4 EUI-64 registers.
            // (The BLE MAC field is unprogrammed on this sub-GHz part and reads 0xFFFFFFFF.)
            uint32_t unique_id_lo = HWREG(FCFG1_BASE + FCFG1_O_MAC_15_4_0);
            uint32_t unique_id_hi = HWREG(FCFG1_BASE + FCFG1_O_MAC_15_4_1);
            CPP_AT_PRINTF("CC1314R10 Unique ID: %02X%02X%02X%02X%02X%02X%02X%02X\r\n", (unique_id_hi >> 24) & 0xFF,
                          (unique_id_hi >> 16) & 0xFF, (unique_id_hi >> 8) & 0xFF, unique_id_hi & 0xFF,
                          (unique_id_lo >> 24) & 0xFF, (unique_id_lo >> 16) & 0xFF, (unique_id_lo >> 8) & 0xFF,
                          unique_id_lo & 0xFF);
            if (object_dictionary.kFirmwareVersionReleaseCandidate == 0) {
                // Indicates a finalized release; no need to print release candidate number.
                CPP_AT_PRINTF("CC1314R10 Firmware Version: %d.%d.%d\r\n", object_dictionary.kFirmwareVersionMajor,
                              object_dictionary.kFirmwareVersionMinor, object_dictionary.kFirmwareVersionPatch);
            } else {
                // Print release candidate number.
                CPP_AT_PRINTF("CC1314R10 Firmware Version: %d.%d.%d-rc%d\r\n", object_dictionary.kFirmwareVersionMajor,
                              object_dictionary.kFirmwareVersionMinor, object_dictionary.kFirmwareVersionPatch,
                              object_dictionary.kFirmwareVersionReleaseCandidate);
            }
            // Debug builds have AT+TX_CW on all bands, Release on LRHF only; tools key off this line.
#ifdef ADSBEE_DEBUG_BUILD
            CPP_AT_PRINTF("CC1314R10 Firmware Build: Debug\r\n");
#else
            CPP_AT_PRINTF("CC1314R10 Firmware Build: Release\r\n");
#endif
            // Board revision decision from the part code above (see ADSBee::BoardHasSyncPullDown()).
            CPP_AT_PRINTF("CC1314R10 SYNC Pull-Down: %s\r\n",
                          adsbee.BoardHasSyncPullDown() ? "Board (m1421 rev D or later)" : "Internal");

            for (uint16_t i = 0; i < SettingsManager::DeviceInfo::kNumOTAKeys; i++) {
                CPP_AT_PRINTF("OTA Key %d: %s\r\n", i, device_info.ota_keys[i]);
            }

            CPP_AT_SILENT_SUCCESS();
            break;
        }
        case '=': {
            // AT+DEVICE_INFO=<programming_password>,<device_info_version>,<part_code>,<ota_key_0>,<ota_key_1>
            if (!CPP_AT_HAS_ARG(0)) {
                CPP_AT_ERROR("Missing programming password.");
            } else {
                uint32_t programming_password;
                CPP_AT_TRY_ARG2NUM_BASE(0, programming_password, 16);
                if (programming_password != kDeviceInfoProgrammingPassword) {
                    CPP_AT_ERROR("Programming password 0x%x does not match.", programming_password);
                }
                // Program device information here.
                SettingsManager::DeviceInfo device_info;

                if (CPP_AT_HAS_ARG(1)) {
                    uint16_t device_info_version;
                    CPP_AT_TRY_ARG2NUM(1, device_info_version);
                    if (device_info_version != kDeviceInfoVersion) {
                        CPP_AT_ERROR("Device info version must be %d, got %d.", kDeviceInfoVersion,
                                     device_info_version);
                    }
                    // Start from the stored device info so fields left out keep their values, then store the
                    // current version: on a blank module the stored version word is 0xFFFFFFFF.
                    settings_manager.GetDeviceInfo(device_info);
                    device_info.device_info_version = kDeviceInfoVersion;
                }
                // Else (no argument provided for device info), use default values for everything.
                if (CPP_AT_HAS_ARG(2)) {
                    // Copy part code while guarding against part codes that are too long.
                    strncpy(device_info.part_code, args[2].data(), SettingsManager::DeviceInfo::kPartCodeLen);
                    device_info.part_code[SettingsManager::DeviceInfo::kPartCodeLen] = '\0';
                }
                for (uint16_t i = 0; i < SettingsManager::DeviceInfo::kNumOTAKeys; i++) {
                    uint16_t arg_index = i + 3;
                    if (CPP_AT_HAS_ARG(arg_index)) {
                        // Set OTA key 0.
                        strncpy(device_info.ota_keys[i], args[arg_index].data(),
                                SettingsManager::DeviceInfo::kOTAKeyMaxLen);
                        device_info.ota_keys[i][SettingsManager::DeviceInfo::kOTAKeyMaxLen] = '\0';
                    }
                }
                if (settings_manager.SetDeviceInfo(device_info)) {
                    CPP_AT_SUCCESS();
                }
                CPP_AT_ERROR("Error while attempting to set device info.");
            }
            break;
        }
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATASTERIXSACSICCallback) {
    switch (op) {
        case '?':
            CPP_AT_CMD_PRINTF("=%u,%u", settings_manager.settings.asterix_sac, settings_manager.settings.asterix_sic);
            CPP_AT_SILENT_SUCCESS();
            break;
        case '=':
            if (!(CPP_AT_HAS_ARG(0) && CPP_AT_HAS_ARG(1))) {
                CPP_AT_ERROR("Requires two arguments: AT+ASTERIX_SAC_SIC=<sac>,<sic>.");
            }
            uint16_t sac, sic;
            CPP_AT_TRY_ARG2NUM(0, sac);
            CPP_AT_TRY_ARG2NUM(1, sic);
            if (sac > 255 || sic > 255) {
                CPP_AT_ERROR("SAC and SIC must be between 0 and 255.");
            }
            settings_manager.settings.asterix_sac = static_cast<uint8_t>(sac);
            settings_manager.settings.asterix_sic = static_cast<uint8_t>(sic);
            CPP_AT_SUCCESS();
            break;
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATMAVLINKIDCallback) {
    switch (op) {
        case '?':
            CPP_AT_PRINTF("System ID: %d\r\nComponent ID: %d\r\n", settings_manager.settings.mavlink_system_id,
                          settings_manager.settings.mavlink_component_id);
            CPP_AT_SILENT_SUCCESS();
            break;
        case '=':
            if (!(CPP_AT_HAS_ARG(0) && CPP_AT_HAS_ARG(1))) {
                CPP_AT_ERROR("Requires two arguments: AT+MAVLINK_ID=<system_id>,<component_id>.");
            }
            uint16_t system_id, component_id;
            CPP_AT_TRY_ARG2NUM(0, system_id);
            CPP_AT_TRY_ARG2NUM(1, component_id);
            if (system_id < 1 || system_id > 255) {
                CPP_AT_ERROR("System ID must be between 1 and 255.");
            }
            if (component_id < 1 || component_id > 255) {
                CPP_AT_ERROR("Component ID must be between 1 and 255.");
            }
            settings_manager.settings.mavlink_system_id = static_cast<uint8_t>(system_id);
            settings_manager.settings.mavlink_component_id = static_cast<uint8_t>(component_id);
            CPP_AT_SUCCESS();
            break;
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}
CPP_AT_CALLBACK(CommsManager::ATFilterAltitudeFtCallback) {
    switch (op) {
        case '?':
            CPP_AT_CMD_PRINTF("=%s,%ld,%ld", AltitudeFilterModeStr(settings_manager.settings.filter_altitude_mode),
                              (long)settings_manager.settings.filter_altitude_a_ft,
                              (long)settings_manager.settings.filter_altitude_b_ft);
            CPP_AT_SILENT_SUCCESS();
            break;
        case '=': {
            uint8_t mode = settings_manager.settings.filter_altitude_mode;
            int32_t a_ft = settings_manager.settings.filter_altitude_a_ft;
            int32_t b_ft = settings_manager.settings.filter_altitude_b_ft;
            if (CPP_AT_HAS_ARG(0) && !ParseAltitudeFilterMode(args[0].data(), args[0].size(), mode)) {
                CPP_AT_ERROR("Mode must be OFF, ABOVE, BELOW, BETWEEN or NEAR_RX.");
            }
            if (CPP_AT_HAS_ARG(1)) {
                CPP_AT_TRY_ARG2NUM(1, a_ft);
            }
            if (CPP_AT_HAS_ARG(2)) {
                CPP_AT_TRY_ARG2NUM(2, b_ft);
            }
            if (a_ft < kAltitudeFilterMinFt || a_ft > kAltitudeFilterMaxFt || b_ft < kAltitudeFilterMinFt ||
                b_ft > kAltitudeFilterMaxFt) {
                CPP_AT_ERROR("Altitudes must be %ld to %ld ft.", (long)kAltitudeFilterMinFt, (long)kAltitudeFilterMaxFt);
            }
            if (mode == kAltitudeFilterBetween && a_ft > b_ft) {
                CPP_AT_ERROR("BETWEEN needs a <= b.");
            }
            if (mode == kAltitudeFilterNearRx && a_ft <= 0) {
                CPP_AT_ERROR("NEAR_RX needs a > 0.");
            }
            settings_manager.settings.filter_altitude_mode = mode;
            settings_manager.settings.filter_altitude_a_ft = a_ft;
            settings_manager.settings.filter_altitude_b_ft = b_ft;
            CPP_AT_SUCCESS();
            break;
        }
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATFilterDistanceNMCallback) {
    using Settings = SettingsManager::Settings;
    switch (op) {
        case '?':
            CPP_AT_CMD_PRINTF("=%d,%lu.%lu", settings_manager.settings.filter_distance_enabled,
                              static_cast<unsigned long>(settings_manager.settings.filter_distance_deci_nm / 10),
                              static_cast<unsigned long>(settings_manager.settings.filter_distance_deci_nm % 10));
            CPP_AT_SILENT_SUCCESS();
            break;
        case '=': {
            bool enabled = settings_manager.settings.filter_distance_enabled;
            uint32_t deci_nm = settings_manager.settings.filter_distance_deci_nm;
            if (CPP_AT_HAS_ARG(0)) {
                CPP_AT_TRY_ARG2NUM(0, enabled);
            }
            if (CPP_AT_HAS_ARG(1) && (!ParseDeciNm(args[1].data(), args[1].size(), deci_nm,
                                                   Settings::kMaxFilterDistanceDeciNm) ||
                                      deci_nm < Settings::kMinFilterDistanceDeciNm)) {
                CPP_AT_ERROR("Distance must be 0.1 to 10000.0 nm, e.g. 50 or 12.5.");
            }
            settings_manager.settings.filter_distance_enabled = enabled;
            settings_manager.settings.filter_distance_deci_nm = deci_nm;
            CPP_AT_SUCCESS();
            break;
        }
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}


CPP_AT_CALLBACK(CommsManager::ATLEDBlinkCallback) {
    switch (op) {
        case '=': {
            uint32_t duration_ms;
            CPP_AT_TRY_ARG2NUM(0, duration_ms);
            if (!LEDBlinkArgs::DurationIsValid(duration_ms)) {
                CPP_AT_ERROR("Duration must be 1-%lu ms.", (unsigned long)LEDBlinkArgs::kMaxDurationMs);
            }
            // Parse all LED tokens before blinking anything so an invalid token doesn't half-execute the command.
            LEDBlinkArgs::Selection selection;
            uint16_t bad_index = 0;
            switch (LEDBlinkArgs::ParseLEDs(&args[1], num_args - 1, selection, bad_index)) {
                case LEDBlinkArgs::kOK:
                    break;
                case LEDBlinkArgs::kNoNetworkLED:
                    CPP_AT_ERROR("No NETWORK LED on the ADSBee 1421. Must be 1090, SUBG, or ALL.");
                    break;
                default:
                    CPP_AT_ERROR("Invalid LED '%.*s'. Must be 1090, SUBG, or ALL.", (int)args[1 + bad_index].length(),
                                 args[1 + bad_index].data());
                    break;
            }
            if (selection.led_1090) {
                leds.ForceBlinkLED(bsp.k1090LEDPin, duration_ms);
            }
            if (selection.led_subg) {
                leds.ForceBlinkLED(bsp.kSubGLEDPin, duration_ms);
            }
            CPP_AT_SUCCESS();
            break;
        }
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATLEDEnableCallback) {
    switch (op) {
        case '?':
            CPP_AT_CMD_PRINTF("=%d", settings_manager.settings.led_enabled);
            CPP_AT_SILENT_SUCCESS();
            break;
        case '=':
            if (CPP_AT_HAS_ARG(0)) {
                bool enabled;
                CPP_AT_TRY_ARG2NUM(0, enabled);
                // A lit LED goes off within 1 ms (LEDs::Update()), unless it's a forced blink.
                settings_manager.settings.led_enabled = enabled;
                CPP_AT_SUCCESS();
            }
            break;
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATLogLevelCallback) {
    switch (op) {
        case '?':
            // AT+CONFIG mode query.
            CPP_AT_CMD_PRINTF("=%s", SettingsManager::kConsoleLogLevelStrs[settings_manager.settings.log_level]);
            CPP_AT_SILENT_SUCCESS();
            break;
        case '=':
            // AT+CONFIG set command.
            if (!CPP_AT_HAS_ARG(0)) {
                CPP_AT_ERROR("Need to specify a config mode to run.");
            }
            for (uint16_t i = 0; i < SettingsManager::kNumLogLevels; i++) {
                if (args[0].compare(SettingsManager::kConsoleLogLevelStrs[i]) == 0) {
                    settings_manager.settings.log_level = static_cast<SettingsManager::LogLevel>(i);
                    CPP_AT_SUCCESS();
                }
            }
            CPP_AT_ERROR("Verbosity level %s not recognized.", args[0].data());
            break;
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATLREnableCallback) {
    switch (op) {
        case '?':
            CPP_AT_CMD_PRINTF("=%d", adsbee.LR2021IsEnabled());
            CPP_AT_SILENT_SUCCESS();
            break;
        case '=': {
            if (!CPP_AT_HAS_ARG(0)) {
                CPP_AT_ERROR("Requires an argument: AT+LR_ENABLE=<enabled [1,0]>.");
            }
            bool enabled;
            CPP_AT_TRY_ARG2NUM(0, enabled);
            if (!adsbee.SetLR2021Enabled(enabled)) {
                CPP_AT_ERROR("Failed to %s the LR2021 interface.", enabled ? "enable" : "disable");
            }
            CPP_AT_SUCCESS();
            break;
        }
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATR1090GainCallback) {
    switch (op) {
        case '?': {
            uint8_t gain = adsbee.GetR1090Gain();
            if (gain == 0) {
                CPP_AT_CMD_PRINTF("=AUTO");
            } else {
                CPP_AT_CMD_PRINTF("=%u", gain);
            }
            CPP_AT_SILENT_SUCCESS();
            break;
        } case '=': {
            if (!CPP_AT_HAS_ARG(0)) {
                CPP_AT_ERROR("Need to specify a gain step (AUTO or 0=auto, 1-15).");
            }
            if (args[0].compare("AUTO") == 0) {
                settings_manager.settings.r1090_gain = 0;
                adsbee.SetR1090Gain(0);
                CPP_AT_SUCCESS();
            }
            uint16_t gain;
            CPP_AT_TRY_ARG2NUM(0, gain);
            if (gain > 15) {
                CPP_AT_ERROR("Gain step %u out of range (0=auto, 1-15).", gain);
            }
            settings_manager.settings.r1090_gain = static_cast<uint8_t>(gain);
            adsbee.SetR1090Gain(static_cast<uint8_t>(gain));
            CPP_AT_SUCCESS();
            break;
        }
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATR1090PreambleCallback) {
    switch (op) {
        case '?':
            CPP_AT_CMD_PRINTF("=%s", SettingsManager::kR1090PreambleModeStrs[adsbee.GetR1090PreambleMode()]);
            CPP_AT_SILENT_SUCCESS();
            break;
        case '=':
            if (!CPP_AT_HAS_ARG(0)) {
                CPP_AT_ERROR("Need to specify a Mode S preamble mode.");
            }
            for (uint16_t i = 0; i < SettingsManager::kNumR1090PreambleModes; i++) {
                if (args[0].compare(SettingsManager::kR1090PreambleModeStrs[i]) == 0) {
                    SettingsManager::R1090PreambleMode mode = static_cast<SettingsManager::R1090PreambleMode>(i);
                    settings_manager.settings.r1090_preamble_mode = mode;
                    adsbee.SetR1090PreambleMode(mode);
                    CPP_AT_SUCCESS();
                }
            }
            CPP_AT_ERROR("Mode S preamble mode %s not recognized.", args[0].data());
            break;
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATOokThresholdCallback) {
    // t-1860 bench only: Semtech's OOK detection threshold override (datasheet 22.1). Not saved in settings.
    switch (op) {
        case '?':
            CPP_AT_CMD_PRINTF("=%d,default=%d,final=%d,noise_dbm=%d.%d,pram=%u,chip=0x%04X,pram_marker=0x%08lX",
                              adsbee.lr2021.ook_threshold_override_db, adsbee.lr2021.ook_threshold_default_db(),
                              adsbee.lr2021.ook_threshold_final_db(), adsbee.lr2021.noise_half_dbm() / 2,
                              (adsbee.lr2021.noise_half_dbm() % 2) ? 5 : 0,
                              static_cast<unsigned>(adsbee.lr2021.pram_state()), adsbee.lr2021.chip_version(),
                              (unsigned long)adsbee.lr2021.pram_marker_version());
            CPP_AT_SILENT_SUCCESS();
            break;
        case '=': {
            if (!CPP_AT_HAS_ARG(0)) {
                CPP_AT_ERROR("Need a threshold in dB (-138..-11), or OFF.");
            }
            int value = 0;
            if (args[0].compare("OFF") != 0) {
                CPP_AT_TRY_ARG2NUM(0, value);
                if (value < -138 || value > -11) {
                    CPP_AT_ERROR("Threshold %d dB out of range (-138..-11).", value);
                }
            }
            adsbee.lr2021.ook_threshold_override_db = static_cast<int16_t>(value);
            adsbee.SetR1090PreambleMode(adsbee.GetR1090PreambleMode());  // Re-applies the receiver config.
            CPP_AT_SUCCESS();
            break;
        }
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATLrRegCallback) {
    // t-1879 bench only: LR2021 regulator (LDO / SIMO DC-DC), Semtech's host DC-DC workaround, PRAM. Not saved.
    switch (op) {
        case '?': {
            uint32_t regs[4] = {0, 0, 0, 0};
            const bool read_ok = adsbee.lr2021.ReadRegulatorRegs(regs);
            CPP_AT_CMD_PRINTF("=%u,%u,%u,applied=%u,pram=%u,read=%u,sw=0x%08lX,freq=0x%08lX,adc=0x%08lX,path=0x%08lX,"
                              "noise_x2=%d,cal=0x%02X",
                              static_cast<unsigned>(adsbee.lr2021.reg_mode), static_cast<unsigned>(adsbee.lr2021.dcdc_workaround),
                              adsbee.lr2021.pram_enable ? 1u : 0u, adsbee.lr2021.reg_mode_ok() ? 1u : 0u,
                              static_cast<unsigned>(adsbee.lr2021.pram_state()), read_ok ? 1u : 0u,
                              (unsigned long)regs[0], (unsigned long)regs[1], (unsigned long)regs[2],
                              (unsigned long)regs[3], adsbee.lr2021.noise_half_dbm(), adsbee.lr2021.reg_calibrate_mask);
            CPP_AT_SILENT_SUCCESS();
            break;
        }
        case '=': {
            unsigned simo = 0, workaround = 0, pram = 0, cal = 0;
            if (!CPP_AT_HAS_ARG(0)) {
                CPP_AT_ERROR("Need <simo 0|2>[,<workaround 0..3>[,<pram 0|1>[,<cal mask>]]].");
            }
            CPP_AT_TRY_ARG2NUM(0, simo);
            if (CPP_AT_HAS_ARG(1)) {
                CPP_AT_TRY_ARG2NUM(1, workaround);
            }
            if (CPP_AT_HAS_ARG(2)) {
                CPP_AT_TRY_ARG2NUM(2, pram);
            }
            if (CPP_AT_HAS_ARG(3)) {
                CPP_AT_TRY_ARG2NUM(3, cal);
            }
            if ((simo != 0 && simo != 2) || workaround > 3 || pram > 1 || cal > 0x6F) {
                CPP_AT_ERROR("simo is 0 (LDO) or 2 (SIMO); workaround is 0, 1 (v1.x driver), 2 (as the PRAM) or 3 (AT+LR_DCDC); pram is 0 or 1; cal is a Calibrate block mask.");
            }
            adsbee.lr2021.reg_mode = simo == 2 ? LR2021::kSimoNormal : LR2021::kSimoOff;
            adsbee.lr2021.dcdc_workaround = static_cast<uint8_t>(workaround);
            adsbee.lr2021.pram_enable = pram == 1;
            adsbee.lr2021.reg_calibrate_mask = static_cast<uint8_t>(cal);
            adsbee.SetR1090PreambleMode(adsbee.GetR1090PreambleMode());  // Re-applies the receiver config.
            CPP_AT_SUCCESS();
            break;
        }
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATLrDcdcCallback) {
    // t-1879 bench only: SIMO switcher settings for AT+LR_REG workaround 3. Takes effect with the next AT+LR_REG=.
    if (op == '?') {
        CPP_AT_CMD_PRINTF("=%u,%u,%u,%u", adsbee.lr2021.dcdc_custom_rise, adsbee.lr2021.dcdc_custom_fall,
                          adsbee.lr2021.dcdc_custom_freq_khz, adsbee.lr2021.dcdc_custom_rx_bit ? 1u : 0u);
        CPP_AT_SILENT_SUCCESS();
    }
    unsigned rise = 0, fall = 0, freq_khz = 0, rx_bit = 0;
    if (op != '=' || !(CPP_AT_HAS_ARG(0) && CPP_AT_HAS_ARG(1) && CPP_AT_HAS_ARG(2) && CPP_AT_HAS_ARG(3))) {
        CPP_AT_ERROR("AT+LR_DCDC=<rise 0..15>,<fall 0..15>,<freq_kHz 500..8000>,<bit13 0|1>");
    }
    CPP_AT_TRY_ARG2NUM(0, rise);
    CPP_AT_TRY_ARG2NUM(1, fall);
    CPP_AT_TRY_ARG2NUM(2, freq_khz);
    CPP_AT_TRY_ARG2NUM(3, rx_bit);
    if (rise > 15 || fall > 15 || freq_khz < 500 || freq_khz > 8000 || rx_bit > 1) {
        CPP_AT_ERROR("rise and fall 0..15, freq 500..8000 kHz, bit13 0 or 1.");
    }
    adsbee.lr2021.dcdc_custom_rise = static_cast<uint8_t>(rise);
    adsbee.lr2021.dcdc_custom_fall = static_cast<uint8_t>(fall);
    adsbee.lr2021.dcdc_custom_freq_khz = static_cast<uint16_t>(freq_khz);
    adsbee.lr2021.dcdc_custom_rx_bit = rx_bit == 1;
    CPP_AT_SUCCESS();
}

CPP_AT_CALLBACK(CommsManager::ATLrScanCallback) {
    // t-1879 bench only: LR2021 noise floor against frequency on the 1090 path (3 MHz OOK bandwidth, AGC), with the
    // regulator choice of AT+LR_REG: looks for DC-DC spurs. Blocks the main loop; reception restarts afterwards.
    if (op != '=' || !(CPP_AT_HAS_ARG(0) && CPP_AT_HAS_ARG(1) && CPP_AT_HAS_ARG(2))) {
        CPP_AT_ERROR("AT+LR_SCAN=<start_kHz>,<stop_kHz>,<step_kHz>[,<samples 8..255>]");
    }
    uint32_t start_khz = 0, stop_khz = 0, step_khz = 0;
    unsigned samples = 64;
    CPP_AT_TRY_ARG2NUM(0, start_khz);
    CPP_AT_TRY_ARG2NUM(1, stop_khz);
    CPP_AT_TRY_ARG2NUM(2, step_khz);
    if (CPP_AT_HAS_ARG(3)) {
        CPP_AT_TRY_ARG2NUM(3, samples);
    }
    if (start_khz < 400000 || stop_khz > 1200000 || stop_khz < start_khz || step_khz == 0 ||
        (stop_khz - start_khz) / step_khz > 400 || samples < 8 || samples > 255) {
        CPP_AT_ERROR("Range 400000..1200000 kHz, at most 401 points, 8..255 samples.");
    }
    if (!adsbee.LR2021IsEnabled()) {
        CPP_AT_ERROR("LR2021 interface disabled (AT+LR_ENABLE=0).");
    }
    static uint16_t v[255];
    for (uint32_t f = start_khz; f <= stop_khz; f += step_khz) {
        adsbee.FeedWatchdog();
        if (!adsbee.lr2021.StartRssiScan(/*use_hf_path=*/false, f * 1000u)) {
            CPP_AT_PRINTF("+LR_SCAN %lu,FAIL\r\n", (unsigned long)f);
            continue;
        }
        sleep_ms_blocking(3);  // RX and AGC settle.
        unsigned n = 0;
        uint32_t sum = 0;
        for (unsigned i = 0; i < samples; i++) {
            LR2021::RssiInstRsp rsp;
            if (adsbee.lr2021.GetRssiInst(&rsp)) {
                v[n++] = rsp.rssi;  // Power (dBm) = -rssi / 2.
                sum += rsp.rssi;
            }
        }
        if (n == 0) {
            CPP_AT_PRINTF("+LR_SCAN %lu,NONE\r\n", (unsigned long)f);
            continue;
        }
        for (unsigned i = 1; i < n; i++) {  // Insertion sort, n <= 255.
            for (unsigned j = i; j > 0 && v[j - 1] > v[j]; j--) {
                const uint16_t t = v[j];
                v[j] = v[j - 1];
                v[j - 1] = t;
            }
        }
        // kHz, median, strongest, weakest (half dBm, negative), mean of the raw values x10.
        CPP_AT_PRINTF("+LR_SCAN %lu,%d,%d,%d,%lu\r\n", (unsigned long)f, -static_cast<int>(v[n / 2]),
                      -static_cast<int>(v[0]), -static_cast<int>(v[n - 1]), (unsigned long)(sum * 10 / n));
    }
    if (!adsbee.Init()) {  // Back to 1090 MHz reception.
        CPP_AT_ERROR("Failed to restore normal reception.");
    }
    CPP_AT_SUCCESS();
}

CPP_AT_CALLBACK(CommsManager::ATSubgRssiCallback) {
    // t-1909 bench only: CC1314 in-band RSSI of the running sub-GHz receiver (UAT 978 / ADS-L 868.x, no retune), and
    // the CC1314 regulator state: AON_PMCTL PWRCTL (bit0 DCDC_EN = DC-DC in recharge, bit2 DCDC_ACTIVE = DC-DC in
    // active mode) and CCFG MODE_CONF (bit 27 DCDC_RECHARGE, bit 26 DCDC_ACTIVE; 0 = DC-DC used).
    // AT+SUBG_RSSI=<samples 1..20000>[,<spacing_us 50..10000>]
    if (op != '=' && op != '?') {
        CPP_AT_ERROR("Operator '%c' not supported.", op);
    }
    uint32_t n = 2000, spacing_us = 250;
    if (op == '=') {
        if (CPP_AT_HAS_ARG(0)) CPP_AT_TRY_ARG2NUM(0, n);
        if (CPP_AT_HAS_ARG(1)) CPP_AT_TRY_ARG2NUM(1, spacing_us);
        if (n < 1 || n > 20000 || spacing_us < 50 || spacing_us > 10000) {
            CPP_AT_ERROR("Need samples 1..20000 and spacing 50..10000 us.");
        }
    } else {
        n = 0;
    }
    uint32_t hist[96] = {0};  // -140..-45 dBm in 1 dB bins.
    uint32_t valid = 0, invalid = 0, below = 0, above = 0;
    int32_t sum = 0;
    int rmin = 127, rmax = -128;
    for (uint32_t i = 0; i < n; i++) {
        int8_t r = subg_radio.ReadLiveRssiDbm();
        if (r == -128) {
            invalid++;
        } else {
            valid++;
            sum += r;
            if (r < rmin) rmin = r;
            if (r > rmax) rmax = r;
            if (r < -140) below++;
            else if (r > -45) above++;
            else hist[r + 140]++;
        }
        if ((i & 255) == 0) adsbee.FeedWatchdog();
        sleep_us_blocking(spacing_us);
    }
    auto pct = [&](uint32_t p) -> int {
        if (valid == 0) return 0;
        uint32_t target = (valid * p + 99) / 100, acc = below;
        if (acc >= target) return -141;
        for (int b = 0; b < 96; b++) {
            acc += hist[b];
            if (acc >= target) return b - 140;
        }
        return -44;
    };
    uint32_t pwrctl = HWREG(AON_PMCTL_BASE + AON_PMCTL_O_PWRCTL);
    uint32_t mode_conf = HWREG(CCFG_BASE + CCFG_O_MODE_CONF);
    CPP_AT_CMD_PRINTF("=n=%lu,valid=%lu,invalid=%lu,mean_x10=%ld,p10=%d,p50=%d,p90=%d,min=%d,max=%d,pwrctl=0x%08lX,"
                      "mode_conf=0x%08lX,subg_mode=%d",
                      (unsigned long)n, (unsigned long)valid, (unsigned long)invalid,
                      valid ? (long)((sum * 10) / (int32_t)valid) : 0L, pct(10), pct(50), pct(90), valid ? rmin : 0,
                      valid ? rmax : 0, (unsigned long)pwrctl, (unsigned long)mode_conf,
                      (int)settings_manager.settings.subg_mode);
    CPP_AT_SUCCESS();
}

CPP_AT_CALLBACK(CommsManager::ATR1090RxBoostCallback) {
    switch (op) {
        case '?': {
            CPP_AT_CMD_PRINTF("=%u", adsbee.GetR1090RxBoost());
            CPP_AT_SILENT_SUCCESS();
            break;
        }
        case '=': {
            if (!CPP_AT_HAS_ARG(0)) {
                CPP_AT_ERROR("Need to specify a boost level (0=off, 1-7, 7=max).");
            }
            uint16_t rx_boost;
            CPP_AT_TRY_ARG2NUM(0, rx_boost);
            if (rx_boost > LR2021::RxBoost::kBoostMax) {
                CPP_AT_ERROR("Boost level %u out of range (0=off, 1-7).", rx_boost);
            }
            settings_manager.settings.r1090_rx_boost = static_cast<uint8_t>(rx_boost);
            adsbee.SetR1090RxBoost(static_cast<uint8_t>(rx_boost));
            CPP_AT_SUCCESS();
            break;
        }
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATRxStatsCallback) {
    // Both branches read/write LR2021 registers over SPI; with the interface disabled the chip is in
    // reset and the bus is released, so WaitUntilReady would stall ~100 ms before failing. Fail fast.
    if (!adsbee.LR2021IsEnabled()) {
        CPP_AT_ERROR("LR2021 interface disabled (AT+LR_ENABLE=0); chip stats unavailable.");
    }
    switch (op) {
        case '?': {
            LR2021::OokRxStatsAdv stats = {};
            // A rejected config holds the chip in reset with no stats, so report its counters as 0.
            if (!adsbee.ReceiverConfigRejected() && !adsbee.lr2021.GetOokRxStatsAdv(&stats)) {
                CPP_AT_ERROR("Failed to read LR2021 Rx stats.");
            }
            // One line in two prints: each print formats into a 1000-byte buffer.
            CPP_AT_PRINTF(
                "%s=pkt_rx=%u,crc_error=%u,len_error=%u,pbl_det=%u,sync_ok=%u,sync_fail=%u,timeout=%u,"
                "fifo_full=%lu,q_ovf=%lu,bitflips_fixed=%lu,uat_rx_restarts=%lu,uat_setlen_errs=%lu,"
                "max_loop_us=%lu,max_lr2021_us=%lu,drain_max_us=%lu,"
                "irq_drains=%lu,irq_skip_busy=%lu,irq_skip_slots=%lu,irq_restarts=%lu,irq_timeouts=%lu,"
                "irq_errors=%lu,irq_assists=%lu,tx_stalls=%lu,tx_drops=%lu,tx_ring_hw=%u,"
                "fifo_ovf=%lu,fifo_resyncs=%lu,rx_rearms=%lu,rx_reconfigs=%lu,cfg_fails=%lu,"
                "dma_timeouts=%lu,report_q_ovf=%lu,"
                "validity_reconfigs=%lu,stale_edges=%lu,uat_len_mismatch=%lu,uat_report_q_ovf=%lu,"
                "parse_max_cyc=%lu,decode_max_cyc=%lu,loop_max_cyc=%lu,loop_avg_cyc=%lu,cpu_1090_pm=%lu,"
                "cfg_perrs=%lu,rx_cfg_error=%u,irq_kept_reads=%lu,irq_defer_sync=%lu",
                def.command.data(), stats.pkt_rx, stats.crc_error, stats.len_error, stats.pbl_det, stats.sync_ok,
                stats.sync_fail, stats.timeout, (unsigned long)adsbee.lr2021_fifo_full_count,
                (unsigned long)packet_decoder.raw_queue_overflow_count,
                (unsigned long)packet_decoder.bitflips_fixed_count, (unsigned long)subg_radio.rx_error_restart_count,
                (unsigned long)subg_radio.set_len_error_count,
                (unsigned long)adsbee.max_loop_us, (unsigned long)adsbee.max_lr2021_us,
                (unsigned long)adsbee.lr2021_drain_max_us, (unsigned long)adsbee.lr2021.irq_drain_count,
                (unsigned long)adsbee.lr2021.irq_drain_skip_busy, (unsigned long)adsbee.lr2021.irq_drain_skip_slots,
                (unsigned long)adsbee.lr2021.irq_drain_restarts, (unsigned long)adsbee.lr2021.irq_chain_timeouts,
                (unsigned long)adsbee.lr2021.irq_chain_errors, (unsigned long)adsbee.lr2021.irq_thread_assist_posts,
                (unsigned long)comms_manager.uart_tx_stall_count, (unsigned long)comms_manager.uart_tx_drop_count,
                comms_manager.uart_tx_high_water_bytes, (unsigned long)adsbee.lr2021.fifo_overflow_count,
                (unsigned long)adsbee.lr2021_fifo_resync_count, (unsigned long)adsbee.lr2021_rx_rearm_count,
                (unsigned long)adsbee.lr2021_rx_reconfig_count, (unsigned long)adsbee.lr2021_config_fail_count,
                (unsigned long)adsbee.lr2021.drain_dma_timeouts,
                (unsigned long)comms_manager.mode_s_report_queue_ovf_count,
                (unsigned long)adsbee.lr2021_validity_reconfig_count, (unsigned long)adsbee.lr2021.irq_stale_edges,
                (unsigned long)subg_radio.uat_len_mismatch_count,
                (unsigned long)comms_manager.uat_report_queue_ovf_count,
                (unsigned long)adsbee.parse_capture_max_cycles, (unsigned long)packet_decoder.decode_max_cycles,
                (unsigned long)adsbee.max_loop_cycles,
                (unsigned long)(adsbee.loop_count ? adsbee.loop_total_cycles / adsbee.loop_count : 0),
                (unsigned long)(adsbee.loop_total_cycles
                                    ? adsbee.rx1090_total_cycles * 1000 / adsbee.loop_total_cycles
                                    : 0),
                (unsigned long)adsbee.lr2021_config_perr_count, adsbee.ReceiverConfigRejected() ? 1u : 0u,
                (unsigned long)adsbee.lr2021.irq_drain_kept_reads, (unsigned long)adsbee.lr2021.irq_drain_defer_sync);
            CPP_AT_PRINTF(
                ",mlat_stamped=%lu,mlat_more_pkts=%lu,mlat_more_edges=%lu,mlat_unpaired=%lu,mlat_orphans=%lu,"
                "mlat_edge_drops=%lu,mlat_overruns=%lu,mlat_restarts=%lu,mlat_kicks=%lu,mlat_pending_clears=%lu,"
                "mlat_clear_timeouts=%lu",
                (unsigned long)adsbee.mlat_counters().stamped,
                (unsigned long)adsbee.mlat_counters().unstamped_more_packets,
                (unsigned long)adsbee.mlat_counters().unstamped_more_edges,
                (unsigned long)adsbee.mlat_counters().unstamped_unpaired,
                (unsigned long)adsbee.mlat_counters().orphan_events,
                (unsigned long)adsbee.mlat_counters().dropped_edges, (unsigned long)adsbee.mlat_capture_overruns,
                (unsigned long)adsbee.mlat_timebase_restarts, (unsigned long)mlat_clear_dma::counters().kicks,
                (unsigned long)mlat_clear_dma::counters().pending_clears,
                (unsigned long)mlat_clear_dma::counters().wait_timeouts);
            CPP_AT_PRINTF(",pram=%u,ook_thr_def=%d,ook_thr=%d,noise_x2=%d",  // t-1860 bench
                          static_cast<unsigned>(adsbee.lr2021.pram_state()), adsbee.lr2021.ook_threshold_default_db(),
                          adsbee.lr2021.ook_threshold_final_db(), adsbee.lr2021.noise_half_dbm());
            CPP_AT_PRINTF(
                ",two_bit_found=%lu,fixed_es_1bit=%lu,fixed_es_2bit=%lu,fixed_ap_1bit=%lu,fixed_ap_2bit=%lu,"
                "fixes_rejected=%lu,fixes_skipped=%lu\r\n",
                (unsigned long)packet_decoder.two_bit_fixed_count,
                (unsigned long)adsbee.CorrectedFrames(AircraftDictionary::kCorrectionExtendedSquitter1Bit),
                (unsigned long)adsbee.CorrectedFrames(AircraftDictionary::kCorrectionExtendedSquitter2Bit),
                (unsigned long)adsbee.CorrectedFrames(AircraftDictionary::kCorrectionAddressParity1Bit),
                (unsigned long)adsbee.CorrectedFrames(AircraftDictionary::kCorrectionAddressParity2Bit),
                (unsigned long)adsbee.CorrectedFrames(AircraftDictionary::kCorrectionRejected),
                (unsigned long)adsbee.CorrectedFrames(AircraftDictionary::kCorrectionSkipped));
            CPP_AT_SILENT_SUCCESS();
            break;
        }
        case '=': {
            if (!CPP_AT_HAS_ARG(0) || args[0].compare("RESET") != 0) {
                CPP_AT_ERROR("Only AT+RX_STATS=RESET is supported.");
            }
            if (!adsbee.ReceiverConfigRejected() && !adsbee.lr2021.ResetRxStats()) {  // Held in reset when rejected.
                CPP_AT_ERROR("Failed to reset LR2021 Rx stats.");
            }
            adsbee.lr2021_fifo_full_count = 0;
            adsbee.ResetMlatCounters();
            packet_decoder.raw_queue_overflow_count = 0;
            packet_decoder.bitflips_fixed_count = 0;
            packet_decoder.two_bit_fixed_count = 0;
            adsbee.ResetCorrectedFrames();
            subg_radio.rx_error_restart_count = 0;
            subg_radio.set_len_error_count = 0;
            adsbee.max_loop_us = 0;
            adsbee.max_lr2021_us = 0;
            adsbee.lr2021_drain_max_us = 0;
            adsbee.lr2021.irq_drain_count = 0;
            adsbee.lr2021.irq_drain_skip_busy = 0;
            adsbee.lr2021.irq_drain_kept_reads = 0;
            adsbee.lr2021.irq_drain_defer_sync = 0;
            adsbee.lr2021.irq_drain_skip_slots = 0;
            adsbee.lr2021.irq_drain_restarts = 0;
            adsbee.lr2021.irq_chain_timeouts = 0;
            adsbee.lr2021.irq_chain_errors = 0;
            adsbee.lr2021.irq_thread_assist_posts = 0;
            comms_manager.uart_tx_stall_count = 0;
            comms_manager.uart_tx_drop_count = 0;
            comms_manager.uart_tx_high_water_bytes = 0;
            adsbee.lr2021.fifo_overflow_count = 0;
            adsbee.lr2021_fifo_resync_count = 0;
            adsbee.lr2021_rx_rearm_count = 0;
            adsbee.lr2021_rx_reconfig_count = 0;
            adsbee.lr2021_config_fail_count = 0;
            adsbee.lr2021_config_perr_count = 0;
            adsbee.lr2021.drain_dma_timeouts = 0;
            comms_manager.mode_s_report_queue_ovf_count = 0;
            adsbee.lr2021_validity_reconfig_count = 0;
            adsbee.lr2021.irq_stale_edges = 0;
            subg_radio.uat_len_mismatch_count = 0;
            comms_manager.uat_report_queue_ovf_count = 0;
            adsbee.parse_capture_max_cycles = 0;
            packet_decoder.decode_max_cycles = 0;
            adsbee.max_loop_cycles = 0;
            adsbee.loop_total_cycles = 0;
            adsbee.loop_count = 0;
            adsbee.rx1090_total_cycles = 0;
            CPP_AT_SUCCESS();
            break;
        }
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATProtocolOutCallback) {
    switch (op) {
        case '?':
            // Print out reporting protocols for CONSOLE and COMMS_UART.
            for (uint16_t iface = 0; iface < SettingsManager::SerialInterface::kNumSerialInterfaces; iface++) {
                CPP_AT_CMD_PRINTF(
                    "=%s,%s", SettingsManager::kSerialInterfaceStrs[iface],
                    SettingsManager::kReportingProtocolStrs[settings_manager.settings.reporting_protocols[iface]]);
            }
            CPP_AT_SILENT_SUCCESS();
            break;
        case '=':
            // Set the reporting protocol for a given interface.
            if (!(CPP_AT_HAS_ARG(0) && CPP_AT_HAS_ARG(1))) {
                CPP_AT_ERROR("Requires two arguments: AT+PROTOCOL=<iface>,<protocol>.");
            }

            // Match the selected serial interface. Don't allow selection of the GNSS interface.
            SettingsManager::SerialInterface selected_iface = SettingsManager::SerialInterface::kNumSerialInterfaces;
            for (uint16_t iface = 0; iface < SettingsManager::SerialInterface::kNumSerialInterfaces; iface++) {
                if (args[0].compare(SettingsManager::kSerialInterfaceStrs[iface]) == 0) {
                    selected_iface = static_cast<SettingsManager::SerialInterface>(iface);
                    break;
                }
            }
            if (selected_iface == SettingsManager::kNumSerialInterfaces) {
                CPP_AT_ERROR("Invalid serial interface %s.", args[0].data());
            }

            // Match the selected protocol.
            SettingsManager::ReportingProtocol selected_protocol = SettingsManager::ReportingProtocol::kNumProtocols;
            for (uint16_t protocol = 0; protocol < SettingsManager::ReportingProtocol::kNumProtocols; protocol++) {
                if (args[1].compare(SettingsManager::kReportingProtocolStrs[protocol]) == 0) {
                    selected_protocol = static_cast<SettingsManager::ReportingProtocol>(protocol);
                    break;
                }
            }
            if (selected_protocol == SettingsManager::kNumProtocols) {
                CPP_AT_ERROR("Invalid reporting protocol %s.", args[1].data());
            }

            // Assign the selected protocol to the selected interface.
            settings_manager.settings.reporting_protocols[selected_iface] = selected_protocol;
            CPP_AT_SUCCESS();
            break;
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_HELP_CALLBACK(CommsManager::ATProtocolOutHelpCallback) {
    CPP_AT_PRINTF("\tSet the reporting protocol used on a given serial interface:\r\n");
    CPP_AT_PRINTF("\tAT+PROTOCOL_OUT=<iface>,<protocol>\r\n\t<iface> = ");
    for (uint16_t iface = 0; iface < SettingsManager::SerialInterface::kNumSerialInterfaces; iface++) {
        CPP_AT_PRINTF("%s ", SettingsManager::kSerialInterfaceStrs[iface]);
    }
    CPP_AT_PRINTF("\r\n\t<protocol> = ");
    for (uint16_t protocol = 0; protocol < SettingsManager::ReportingProtocol::kNumProtocols; protocol++) {
        CPP_AT_PRINTF("\t\t%s ", SettingsManager::kReportingProtocolStrs[protocol]);
    }
    CPP_AT_PRINTF("\r\n\tQuery the reporting protocol used on all interfaces:\r\n");
    CPP_AT_PRINTF("\tAT+PROTOCOL_OUT?\r\n\tPROTOCOL_OUT=<iface>,<protocol>\r\n\t...\r\n");
}

CPP_AT_CALLBACK(CommsManager::ATBootloaderPinCallback) {
    switch (op) {
        case '?': {
            // Read from the CCFG flash sector: the value the boot ROM uses at the next reset.
            uint32_t bl_config = CcfgBootloader::ReadBlConfig();
            CPP_AT_CMD_PRINTF("=%d", CcfgBootloader::BackdoorEnabled(bl_config));
            CPP_AT_PRINTF("BL_CONFIG=0x%08lX: ROM bootloader %s, backdoor %s on DIO_%u (active %s)\r\n",
                          (unsigned long)bl_config,
                          CcfgBootloader::RomBootloaderEnabled(bl_config) ? "enabled" : "disabled",
                          CcfgBootloader::BackdoorEnabled(bl_config) ? "enabled" : "disabled",
                          CcfgBootloader::BlPinNumberField(bl_config),
                          CcfgBootloader::BlLevelField(bl_config) ? "high" : "low");
            CPP_AT_SILENT_SUCCESS();
            break;
        }
        case '=': {
            // The password is checked before the CCFG is even read.
            CcfgBootloader::SetArgs set = CcfgBootloader::ParseSetArgs(args, num_args);
            if (!set.ok) {
                CPP_AT_ERROR("%s.", set.error);
            }
            const bool enable = set.enable;

            CcfgBootloader::Plan plan = CcfgBootloader::Prepare(enable);
            if (plan.method == CcfgBootloader::Method::kRefused) {
                CPP_AT_ERROR("Not writing CCFG: %s.", plan.error);
            }
            if (plan.restore_retry) {
                CPP_AT_PRINTF(
                    "A previous CCFG write failed and left the sector in an unknown state: writing the original CCFG "
                    "back first. The requested change is not made by this command.\r\n");
            }
            CPP_AT_PRINTF("BL_CONFIG 0x%08lX -> 0x%08lX: %s\r\n", (unsigned long)plan.old_bl_config,
                          (unsigned long)plan.new_bl_config, CcfgBootloader::MethodStr(plan.method));
            if (set.dry_run) {
                CPP_AT_PRINTF("Dry run: new CCFG image computed and checked in RAM, flash not written.\r\n");
                CPP_AT_SUCCESS();
            }
            if (plan.method == CcfgBootloader::Method::kNoChange) {
                CPP_AT_SUCCESS();
            }

            // Interrupts are masked for the write (an erase takes milliseconds): get queued output out first.
            DrainConsoleTx();
            CcfgBootloader::WriteReport report = CcfgBootloader::Apply(plan, enable);
            if (report.Failed()) {
                // A CCFG the boot ROM can't use leaves only JTAG or the ROM bootloader for recovery, so print it as
                // errors, and in the AT response too when the log level hides errors.
                const bool errors_logged = settings_manager.settings.log_level >= SettingsManager::LogLevel::kErrors;
                CcfgBootloader::FailureBanner(report, [errors_logged](const char* line) {
                    CONSOLE_ERROR("AT+BOOTLOADER_PIN", "%s", line);
                    if (!errors_logged) CPP_AT_PRINTF(TEXT_COLOR_RED "%s" TEXT_COLOR_RESET "\r\n", line);
                });
                CPP_AT_ERROR("CCFG WRITE FAILED (%s): %s.", report.error,
                             CcfgBootloader::WriteResultStr(report.result));
            }
            if (report.result != CcfgBootloader::WriteResult::kOk) {
                CPP_AT_ERROR("Not writing CCFG: %s. CCFG not touched.", report.error);
            }
            CPP_AT_PRINTF("CCFG verified: BL_CONFIG 0x%08lX, CCFG CRC32 0x%08lX.\r\n",
                          (unsigned long)report.readback_bl_config, (unsigned long)report.readback_crc);
            if (plan.restore_retry) {
                CPP_AT_ERROR("Original CCFG written back; the requested change was not made. Send "
                             "AT+BOOTLOADER_PIN=%d,<password> again to make it.",
                             enable);
            }
            CPP_AT_PRINTF("Bootloader backdoor %s; takes effect at the next reset.\r\n",
                          enable ? "enabled" : "disabled");
            if (!enable) {
                CPP_AT_PRINTF(
                    "SYNC no longer enters the ROM bootloader, so the ADSBee 1421 Programmer and other SYNC-based "
                    "tools can't reflash this module. Re-enable with AT+BOOTLOADER_PIN=1,<password> (or use "
                    "JTAG).\r\n");
            }
            CPP_AT_SUCCESS();
            break;
        }
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATConfigHashCallback) {
    switch (op) {
        case '?': {
            settings_manager.CollectLiveSettings();
            uint32_t settings_fleet = SettingsHash::Compute(settings_manager.settings, SettingsHash::kScopeFleet);
            uint32_t settings_full = SettingsHash::Compute(settings_manager.settings, SettingsHash::kScopeFull);
            uint32_t ccfg_crc = CcfgBootloader::ReadCcfgCrc32();

            // The running image can't change, so its CRC32 is calculated once.
            static bool firmware_crc_valid = false;
            static uint32_t firmware_crc = 0;
            static uint32_t firmware_len_bytes = 0;
            if (!firmware_crc_valid) {
                firmware_crc = FlashUtils::ImageCRC32(firmware_len_bytes);
                firmware_crc_valid = true;
            }
            uint32_t firmware = ConfigHasher::Combine(&firmware_crc, 1);
            uint32_t config_hashes[] = {settings_fleet, ccfg_crc, firmware};

            CPP_AT_CMD_PRINTF("=0x%08lX", (unsigned long)ConfigHasher::Combine(config_hashes, 3));
            CPP_AT_PRINTF("SETTINGS_FLEET=0x%08lX (settings version %lu, %u Bytes)\r\n", (unsigned long)settings_fleet,
                          (unsigned long)settings_manager.settings.settings_version,
                          (unsigned)sizeof(SettingsManager::Settings));
            CPP_AT_PRINTF("SETTINGS_FULL=0x%08lX\r\n", (unsigned long)settings_full);
            CPP_AT_PRINTF("CCFG_CC1314=0x%08lX\r\n", (unsigned long)ccfg_crc);
            CPP_AT_PRINTF("FIRMWARE=0x%08lX\r\n", (unsigned long)firmware);
            CPP_AT_PRINTF("FIRMWARE_CC1314=0x%08lX (%lu Bytes)\r\n", (unsigned long)firmware_crc,
                          (unsigned long)firmware_len_bytes);
            CPP_AT_SILENT_SUCCESS();
            break;
        }
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATRebootCallback) {
    adsbee.Reboot();
    // Note: would need to block here if there was a reboot delay.
    CPP_AT_ERROR("Failed to reboot.");
}

CPP_AT_CALLBACK(CommsManager::ATRxEnableCallback) {
    switch (op) {
        case '=':
            if (CPP_AT_HAS_ARG(0)) {
                // All enabled argument is present. Ignore subsequent args. This is useful so that all radios can be
                // disabled or enabled with one argument.
                bool all_enabled;
                CPP_AT_TRY_ARG2NUM(0, all_enabled);
                if (!adsbee.SetRx1090Enabled(all_enabled)) {
                    CPP_AT_ERROR("Failed to %s the 1090 receiver.", all_enabled ? "enable" : "disable");
                }
                if (!adsbee.SetRxSubGHzEnabled(all_enabled)) {
                    CPP_AT_ERROR("Failed to %s the Sub-GHz receiver.", all_enabled ? "enable" : "disable");
                }
            } else {
                if (CPP_AT_HAS_ARG(1)) {
                    bool rx_1090_enabled;
                    CPP_AT_TRY_ARG2NUM(1, rx_1090_enabled);
                    if (!adsbee.SetRx1090Enabled(rx_1090_enabled)) {
                        CPP_AT_ERROR("Failed to %s the 1090 receiver.", rx_1090_enabled ? "enable" : "disable");
                    }
                }
                if (CPP_AT_HAS_ARG(2)) {
                    bool rx_subg_enabled;
                    CPP_AT_TRY_ARG2NUM(2, rx_subg_enabled);
                    if (!adsbee.SetRxSubGHzEnabled(rx_subg_enabled)) {
                        CPP_AT_ERROR("Failed to %s the Sub-GHz receiver.", rx_subg_enabled ? "enable" : "disable");
                    }
                }
            }
            CPP_AT_SUCCESS();
            break;
        case '?':
            CPP_AT_PRINTF("1090 Receiver: %s\r\nSubG Receiver: %s\r\n",
                          adsbee.Rx1090IsEnabled() ? "ENABLED" : "DISABLED",
                          adsbee.RxSubGHzIsEnabled() ? "ENABLED" : "DISABLED");
            CPP_AT_SILENT_SUCCESS();
            break;
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_HELP_CALLBACK(CommsManager::ATRxEnableHelpCallback) {
    CPP_AT_PRINTF(
        "AT+RX_ENABLE=<all_enabled [1,0]>,<1090_enabled [1,0]>,<subg_enabled [1,0]>\r\n\tOK\r\n\tEnables or "
        "disables the receivers. Every argument is optional: leave one empty to keep that receiver as it is. "
        "all_enabled, if given, sets every receiver and the other arguments are ignored.\r\n\tAT+RX_ENABLE=,1,0 "
        "1090MHz only. AT+RX_ENABLE=,0,1 Sub-GHz only. AT+RX_ENABLE=0 all off. AT+RX_ENABLE=1 all on.\r\n\t"
        "AT+RX_ENABLE?\r\n\t1090 Receiver: <1090_enabled [ENABLED,DISABLED]>\r\n\tSubG Receiver: <subg_enabled "
        "[ENABLED,DISABLED]>\r\n\tQuery whether the receivers are enabled.\r\n");
}

void ATRxPositionHelpCallback() {
    CPP_AT_PRINTF(
        "AT+RX_POSITION=<source>,<args>\r\n"
        "\tSet the receiver's position and source.\r\n");
    CPP_AT_PRINTF(
        "\tsource:\r\n"
        "\t\tNONE - No position. No additional args.\r\n"
        "\t\tFIXED - Fixed position set by user. Takes full position as additional args.\r\n"
        "\t\tGNSS - Position from GNSS receiver. Takes no additional args.\r\n"
        "\t\tLOWEST - Bootstrap receiver position from lowest altitude aircraft being tracked. "
        "Takes no additional args.\r\n"
        "\t\tICAO - Bootstrap receiver position from an aircraft with a given ICAO address. Takes an ICAO address as "
        "an additional arg.\r\n");
    CPP_AT_PRINTF(
        "AT+RX_POSITION=FIXED,<lat_deg>,<lon_deg>,<gnss_alt_ft>,<baro_alt_ft>,<heading_deg>,<speed_kts>\r\n"
        "\tlat_deg: Latitude in degrees (-90.0 to 90.0).\r\n"
        "\tlon_deg: Longitude in degrees (-180.0 to 180.0).\r\n"
        "\tgnss_alt_m: GNSS altitude in meters.\r\n"
        "\tbaro_alt_m: Barometric altitude in meters.\r\n"
        "\theading_deg: Heading in degrees [0.0-360.0)."
        "\tspeed_kts: Speed in kts."
        "AT+RX_POSITION=ICAO,<icao>\r\n"
        "\ticao: ICAO address in hex (e.g. 7ABCDEF) of aircraft to use for position bootstrap.\r\n"
        "AT+RX_POSITION?\r\n\tQuery the receiver's position.\r\n");
}

CPP_AT_CALLBACK(CommsManager::ATRxPositionCallback) {
    switch (op) {
        case '?': {
            char lat_str[kAWBDegStrMaxLen], lon_str[kAWBDegStrMaxLen];
            FormatAWBDeg(lat_str, sizeof(lat_str), adsbee.rx_position.latitude_awb, 6);
            FormatAWBDeg(lon_str, sizeof(lon_str), adsbee.rx_position.longitude_awb, 6);
            CPP_AT_PRINTF(
                "Receiver Position:\r\n"
                "\tSource: %s [%s] \r\n"
                "\tLatitude: %s deg\r\n"
                "\tLongitude: %s deg\r\n"
                "\tGNSS Altitude: %d ft\r\n"
                "\tBarometric Altitude: %d ft\r\n"
                "\tHeading: %.1f deg\r\n"
                "\tSpeed: %d kts\r\n"
                "\tICAO: 0x%06X [%s]\r\n",
                SettingsManager::RxPosition::kPositionSourceStrs[adsbee.rx_position.source],
                adsbee.rx_position_available ? "OK" : "NOT AVAILABLE", lat_str, lon_str,
                adsbee.rx_position.gnss_altitude_ft, adsbee.rx_position.baro_altitude_ft,
                adsbee.rx_position.heading_deg, adsbee.rx_position.speed_kts, adsbee.rx_position.icao_address,
                adsbee.rx_position.source ==
                        SettingsManager::RxPosition::PositionSource::kPositionSourceAircraftMatchingICAO
                    ? "IN USE"
                    : "NOT IN USE");
            // if (rx_position.source ==
            //     SettingsManager::RxPosition::PositionSource::kPositionSourceAircraftMatchingICAO) {
            //     CPP_AT_PRINTF("\tICAO: 0x%06X\r\n", rx_position.icao_address);
            // }
            CPP_AT_SILENT_SUCCESS();
            break;
        }
        case '=': {
            if (CPP_AT_HAS_ARG(0)) {
                // Set position source.
                for (uint16_t i = 0; i <= SettingsManager::RxPosition::kNumPositionSources; i++) {
                    if (i == SettingsManager::RxPosition::PositionSource::kNumPositionSources) {
                        CPP_AT_ERROR("Invalid position source %s.", args[0].data());
                    }
                    if (args[0].compare(SettingsManager::RxPosition::kPositionSourceStrs[i]) == 0) {
                        adsbee.rx_position.source = static_cast<SettingsManager::RxPosition::PositionSource>(i);

                        // Post-set actions.
                        switch (adsbee.rx_position.source) {
                            case SettingsManager::RxPosition::PositionSource::kPositionSourceFixed: {
                                // Fixed position is available immediately. The ADSBee::UpdateRxPosition function will
                                // also overwrite this with "true" every loop.
                                adsbee.rx_position_available = true;

                                if (CPP_AT_HAS_ARG(1)) {
                                    // Set latitude.
                                    int32_t latitude_e7;
                                    if (!ParseDegE7(args[1], latitude_e7)) {
                                        CPP_AT_ERROR("Error converting argument 1.");
                                    }
                                    if (latitude_e7 < -900000000 || latitude_e7 > 900000000) {
                                        CPP_AT_ERROR("Latitude %.*s out of range (-90.0 to 90.0).",
                                                     static_cast<int>(args[1].size()), args[1].data());
                                    }
                                    adsbee.rx_position.latitude_awb = DegE7ToAWB(latitude_e7);
                                }
                                if (CPP_AT_HAS_ARG(2)) {
                                    // Set longitude.
                                    int32_t longitude_e7;
                                    if (!ParseDegE7(args[2], longitude_e7)) {
                                        CPP_AT_ERROR("Error converting argument 2.");
                                    }
                                    if (longitude_e7 < -1800000000 || longitude_e7 > 1800000000) {
                                        CPP_AT_ERROR("Longitude %.*s out of range (-180.0 to 180.0).",
                                                     static_cast<int>(args[2].size()), args[2].data());
                                    }
                                    adsbee.rx_position.longitude_awb = DegE7ToAWB(longitude_e7);
                                }
                                if (CPP_AT_HAS_ARG(3)) {
                                    // Set GNSS altitude.
                                    int32_t gnss_altitude_ft;
                                    CPP_AT_TRY_ARG2NUM(3, gnss_altitude_ft);
                                    adsbee.rx_position.gnss_altitude_ft = gnss_altitude_ft;
                                }
                                if (CPP_AT_HAS_ARG(4)) {
                                    // Set barometric altitude.
                                    int32_t baro_altitude_ft;
                                    CPP_AT_TRY_ARG2NUM(4, baro_altitude_ft);
                                    adsbee.rx_position.baro_altitude_ft = baro_altitude_ft;
                                }
                                if (CPP_AT_HAS_ARG(5)) {
                                    // Set heading.
                                    float heading_deg;
                                    CPP_AT_TRY_ARG2NUM(5, heading_deg);
                                    if (heading_deg < 0.0 || heading_deg >= 360.0) {
                                        CPP_AT_ERROR("Heading %.1f out of range [0.0 to 360.0).", heading_deg);
                                    }
                                    adsbee.rx_position.heading_deg = heading_deg;
                                }
                                if (CPP_AT_HAS_ARG(6)) {
                                    // Set speed.
                                    int32_t speed_kts;
                                    CPP_AT_TRY_ARG2NUM(6, speed_kts);
                                    if (speed_kts < 0.0) {
                                        CPP_AT_ERROR("Speed %.1f out of range (>= 0.0).", speed_kts);
                                    }
                                    adsbee.rx_position.speed_kts = speed_kts;
                                }
                                break;
                            }
                            case SettingsManager::RxPosition::PositionSource::kPositionSourceAircraftMatchingICAO: {
                                adsbee.rx_position_available =
                                    false;  // ICAO needs to be found in the dict for position to be valid.

                                if (CPP_AT_HAS_ARG(1)) {
                                    // Set ICAO address.
                                    uint32_t icao_address;
                                    CPP_AT_TRY_ARG2NUM_BASE(1, icao_address, 16);
                                    if (icao_address > 0xFFFFFF) {
                                        CPP_AT_ERROR("ICAO address 0x%X out of range (0x000000 to 0xFFFFFF).",
                                                     icao_address);
                                    }
                                    adsbee.rx_position.icao_address = icao_address;
                                }
                                break;
                            }
                            default: {
                                // Other position sources need to be updated to be available.
                                adsbee.rx_position_available = false;
                                break;
                            }
                        }

                        break;
                    }
                }
            }
            CPP_AT_SUCCESS();
            break;
        }
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

// Prints all settings as one JSON object on a single line: SETTINGS={"CMD":[...],...}.
// Each value is an array ordered to match the web settings GUI's field list for that
// command (the writable AT= args plus query-only extras like position availability),
// using the same value representations as the individual AT queries (enum strings, 0/1
// booleans). BOOTLOADER_PIN is read-only here: the live CCFG backdoor state, as AT+BOOTLOADER_PIN?
// reports it, which is not a saved setting (AT+SETTINGS=SAVE/LOAD/RESET don't touch it).
// Emitted in multiple printf calls to stay under kPrintfBufferMaxSize.
// Keep in sync with SETTINGS_SCHEMA_1421 in
// software/adsbee_1421_console/adsbee_1421_console.html when adding commands. No
// settings on this product hold user-entered strings, so no JSON escaping is needed.
static void PrintSettingsJSON() {
    const SettingsManager::Settings& s = settings_manager.settings;

    char gain_str[8];
    uint8_t gain = adsbee.GetR1090Gain();
    if (gain == 0) {
        snprintf(gain_str, sizeof(gain_str), "\"AUTO\"");
    } else {
        snprintf(gain_str, sizeof(gain_str), "%u", gain);
    }

    CPP_AT_PRINTF("SETTINGS={");
    CPP_AT_PRINTF("\"ASTERIX_SAC_SIC\":[%u,%u],", s.asterix_sac, s.asterix_sic);
    CPP_AT_PRINTF("\"BAUD_RATE\":[%lu],", (unsigned long)comms_manager.GetBaudRate());
    CPP_AT_PRINTF("\"BOOTLOADER_PIN\":[%d],", CcfgBootloader::BackdoorEnabled(CcfgBootloader::ReadBlConfig()));
    CPP_AT_PRINTF("\"FILTER_ALTITUDE_FT\":[\"%s\",%ld,%ld],", AltitudeFilterModeStr(s.filter_altitude_mode),
                  (long)s.filter_altitude_a_ft, (long)s.filter_altitude_b_ft);
    CPP_AT_PRINTF("\"FILTER_DISTANCE_NM\":[%d,%lu.%lu],", s.filter_distance_enabled,
                  static_cast<unsigned long>(s.filter_distance_deci_nm / 10),
                  static_cast<unsigned long>(s.filter_distance_deci_nm % 10));
    CPP_AT_PRINTF("\"LOG_LEVEL\":[\"%s\"],", SettingsManager::kConsoleLogLevelStrs[s.log_level]);
    CPP_AT_PRINTF("\"LR_ENABLE\":[%d],", adsbee.LR2021IsEnabled());
    CPP_AT_PRINTF("\"MAVLINK_ID\":[%d,%d],", s.mavlink_system_id, s.mavlink_component_id);
    CPP_AT_PRINTF("\"PROTOCOL_OUT\":[\"%s\"],",
                  SettingsManager::kReportingProtocolStrs[s.reporting_protocols[SettingsManager::kConsole]]);
    CPP_AT_PRINTF("\"R1090_GAIN\":[%s],", gain_str);
    CPP_AT_PRINTF("\"R1090_PREAMBLE\":[\"%s\"],",
                  SettingsManager::kR1090PreambleModeStrs[adsbee.GetR1090PreambleMode()]);
    CPP_AT_PRINTF("\"R1090_RX_BOOST\":[%u],", adsbee.GetR1090RxBoost());
    CPP_AT_PRINTF("\"RX_ENABLE\":[%d,%d],", adsbee.Rx1090IsEnabled(), adsbee.RxSubGHzIsEnabled());
    char rx_lat_str[kAWBDegStrMaxLen], rx_lon_str[kAWBDegStrMaxLen];
    FormatAWBDeg(rx_lat_str, sizeof(rx_lat_str), adsbee.rx_position.latitude_awb, 6);
    FormatAWBDeg(rx_lon_str, sizeof(rx_lon_str), adsbee.rx_position.longitude_awb, 6);
    CPP_AT_PRINTF("\"RX_POSITION\":[\"%s\",\"%s\",%s,%s,%d,%d,%.1f,%d,\"%06X\"],",
                  SettingsManager::RxPosition::kPositionSourceStrs[adsbee.rx_position.source],
                  adsbee.rx_position_available ? "OK" : "NOT AVAILABLE", rx_lat_str, rx_lon_str,
                  (int)adsbee.rx_position.gnss_altitude_ft, (int)adsbee.rx_position.baro_altitude_ft,
                  adsbee.rx_position.heading_deg, (int)adsbee.rx_position.speed_kts,
                  (unsigned)adsbee.rx_position.icao_address);
    CPP_AT_PRINTF("\"SUBG_MODE\":[\"%s\"],", SettingsManager::kSubGHzModeStrs[subg_radio.GetMode()]);
    CPP_AT_PRINTF("\"WATCHDOG\":[%lu]", (unsigned long)adsbee.GetWatchdogTimeoutSec());
    CPP_AT_PRINTF("}\r\n");
}

CPP_AT_CALLBACK(CommsManager::ATSettingsCallback) {
    switch (op) {
        case '=':
            // Note: Don't allow settings modification from here, do it directly through other commands.
            if (CPP_AT_HAS_ARG(0)) {
                if (args[0].compare("SAVE") == 0) {
                    if (!settings_manager.Save()) {
                        CPP_AT_ERROR("Error while writing to EEPROM.");
                    }
                } else if (args[0].compare("LOAD") == 0) {
                    if (!settings_manager.Load()) {
                        CPP_AT_ERROR("Error while reading from EEPROM.");
                    }
                    // Applied as at boot. OK first: Apply() may switch the console to the saved baud rate.
                    CPP_AT_PRINTF("OK\r\n");
                    if (!settings_manager.Apply()) {
                        CONSOLE_ERROR("CommsManager::ATSettingsCallback", "Loaded settings could not all be applied.");
                    }
                    CPP_AT_SILENT_SUCCESS();
                } else if (args[0].compare("RESET") == 0) {
                    settings_manager.ResetToDefaults();
                    // Acknowledge at the old baud rate first: Apply() may switch the console to the
                    // default baud, and the host must read the OK intact (mirrors the AT+BAUD_RATE
                    // ordering).
                    CPP_AT_PRINTF("OK\r\n");
                    settings_manager.Apply();
                    // Persist. ResetToDefaults() only rewrites the RAM struct, so without this a RESET
                    // is undone by the next reboot -- which made it useless as the documented recovery
                    // from a bad persisted blob, the exact case it exists for. The OK is already on the
                    // wire by now, so a failure can only be logged, not returned.
                    if (!settings_manager.Save()) {
                        CONSOLE_ERROR("CommsManager::ATSettingsCallback",
                                      "Defaults applied but could not be written to flash; they will not "
                                      "survive a reboot.");
                    }
                    CPP_AT_SILENT_SUCCESS();
                } else {
                    CPP_AT_ERROR("Invalid argument %s.", args[0].data());
                }
                CPP_AT_SUCCESS();
            }
            CPP_AT_ERROR("No arguments provided.");
            break;
        case '?':
            if (CPP_AT_HAS_ARG(0)) {
                if (args[0].compare("DUMP") == 0) {
                    // Print settings in AT format.
                    settings_manager.PrintAT();
                } else if (args[0].compare("JSON") == 0) {
                    // Print settings as a single-line JSON object (used by the web GUI).
                    PrintSettingsJSON();
                } else {
                    CPP_AT_ERROR("Invalid argument %s.", args[0].data());
                }
            } else {
                // Print settings in human readable format.
                settings_manager.Print();
            }
            CPP_AT_SUCCESS();
            break;
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATSubGRxModeCallback) {
    switch (op) {
        case '?':
            CPP_AT_CMD_PRINTF("=%s", SettingsManager::kSubGHzModeStrs[subg_radio.GetMode()]);
            CPP_AT_SILENT_SUCCESS();
            break;
        case '=':
            if (!CPP_AT_HAS_ARG(0)) {
                CPP_AT_ERROR("Need to specify a Sub-GHz RX mode.");
            }
            for (uint16_t i = 0; i < SettingsManager::kNumSubGHzRadioModes; i++) {
                if (args[0].compare(SettingsManager::kSubGHzModeStrs[i]) == 0) {
                    SettingsManager::SubGHzRadioMode mode = static_cast<SettingsManager::SubGHzRadioMode>(i);
                    // Apply to the radio first; only mirror into the settings struct once it took, so a failed
                    // restart can't leave RAM settings (and a later AT+SETTINGS=SAVE) disagreeing with the radio.
                    if (!subg_radio.SetMode(mode)) {
                        CPP_AT_ERROR("Failed to restart Sub-GHz RX in mode %s.", args[0].data());
                    }
                    settings_manager.settings.subg_mode = mode;
                    CPP_AT_SUCCESS();
                }
            }
            CPP_AT_ERROR("Sub-GHz RX mode %s not recognized.", args[0].data());
            break;
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATUptimeCallback) {
    switch (op) {
        case '?':
            // Query uptime.
            CPP_AT_CMD_PRINTF("=%u", get_time_since_boot_ms() / kMsPerSec);
            CPP_AT_SILENT_SUCCESS();
            break;
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

CPP_AT_CALLBACK(CommsManager::ATWatchdogCallback) {
    switch (op) {
        case '?': {
            CPP_AT_CMD_PRINTF("=%u\r\n", adsbee.GetWatchdogTimeoutSec());
            CPP_AT_SILENT_SUCCESS();
            break;
        }
        case '=': {
            if (CPP_AT_HAS_ARG(0)) {
                if (args[0].compare("TEST") == 0) {
                    // Block for watdog timeout + 1 seconds to try triggering a watchdog event.
                    uint32_t begin_timestamp_ms = get_time_since_boot_ms();
                    static constexpr uint32_t kDotPrintIntervalMs = 1 * kMsPerSec;
                    uint32_t last_dot_print_timestamp_ms = begin_timestamp_ms;
                    uint32_t watchdog_test_blocking_interval_sec = adsbee.GetWatchdogTimeoutSec() + 1;
                    CPP_AT_PRINTF("Blocking for %d seconds.\r\n", watchdog_test_blocking_interval_sec);
                    while ((get_time_since_boot_ms() - begin_timestamp_ms) / kMsPerSec <
                           watchdog_test_blocking_interval_sec) {
                        if (get_time_since_boot_ms() - last_dot_print_timestamp_ms > kDotPrintIntervalMs) {
                            CPP_AT_PRINTF(".");
                            last_dot_print_timestamp_ms = get_time_since_boot_ms();
                        }
                    }
                    CPP_AT_ERROR("Watchdog failed to trigger in %d seconds.", watchdog_test_blocking_interval_sec);
                } else {
                    uint32_t watchdog_timeout_sec = 0;
                    CPP_AT_TRY_ARG2NUM(0, watchdog_timeout_sec);
                    if (!adsbee.SetWatchdogTimeoutSec(watchdog_timeout_sec)) {
                        CPP_AT_ERROR("Setting watchdog timeout to %d seconds failed.");
                    }
                }
            }
            CPP_AT_SUCCESS();
            break;
        }
        default: {
            CPP_AT_ERROR("Operator %c not supported.", op);
        }
    }
    CPP_AT_ERROR("Operator '%c' not supported.", op);
}

#ifdef HARDWARE_UNIT_TESTS
// Wide, datasheet-derived per-band frequency bounds (MHz), shared by TX_CW and RX_CW. The board
// baluns are tuned for the operating frequencies (978 / 1090 / 2400), so off-target carriers
// radiate (and receive) weakly.
static constexpr uint16_t kSubGMinMHz = 718;
static constexpr uint16_t kSubGMaxMHz = 1054;
static constexpr uint16_t kLrLfMinMHz = 150;
static constexpr uint16_t kLrLfMaxMHz = 1100;
static constexpr uint16_t kLrHfMinMHz = 1900;
static constexpr uint16_t kLrHfMaxMHz = 2700;

// Transmits RF on demand: all bands in Debug builds, LRHF (2.4 GHz) only in Release (ADSBEE_DEBUG_BUILD).
CPP_AT_CALLBACK(CommsManager::ATTxCWCallback) {
    // LR2021 TX power bounds, in whole dBm (DS.LR2021: LF -9.5..22 dBm, HF -19.5..12 dBm).
#ifdef ADSBEE_DEBUG_BUILD
    static constexpr int32_t kLrLfMinPowerDbm = -9;
    static constexpr int32_t kLrLfMaxPowerDbm = 22;
#endif
    static constexpr int32_t kLrHfMinPowerDbm = -19;
    static constexpr int32_t kLrHfMaxPowerDbm = 12;
    static constexpr int8_t kDefaultPowerDbm = 0;

    if (op != '=') {
        CPP_AT_ERROR("Operator '%c' not supported.", op);
    }
    if (!(CPP_AT_HAS_ARG(0) && CPP_AT_HAS_ARG(1))) {
#ifdef ADSBEE_DEBUG_BUILD
        CPP_AT_ERROR(
            "Requires at least two arguments: AT+TX_CW=<band [SUBG LRLF LRHF]>,<freq_MHz>[,<power_dBm> (LRLF/LRHF "
            "only)].");
#else
        CPP_AT_ERROR("Requires at least two arguments: AT+TX_CW=LRHF,<freq_MHz>[,<power_dBm>].");
#endif
    }
#ifndef ADSBEE_DEBUG_BUILD
    if (args[0].compare("LRHF") != 0) {
        CPP_AT_ERROR("Band '%s' unavailable: AT+TX_CW is LRHF only in Release builds.", args[0].data());
    }
#endif
    // Frequency accepts fractional MHz (e.g. 2400.1) so the LR2021 bands can be swept at sub-MHz steps for
    // filter characterization. It is rounded to the nearest kHz to keep float error out of the Hz value.
    float freq_mhz_f = 0.0f;
    CPP_AT_TRY_ARG2NUM(1, freq_mhz_f);
    // The upper bound sits well above every band but low enough that freq_hz below can't wrap a uint32_t.
    if (!(freq_mhz_f >= 0.0f) || freq_mhz_f > 4000.0f) {
        CPP_AT_ERROR("Invalid frequency '%s'.", args[1].data());
    }
    uint32_t freq_khz = (uint32_t)lroundf(freq_mhz_f * 1000.0f);
    uint32_t freq_hz = freq_khz * 1000u;
    uint16_t freq_mhz = (uint16_t)(freq_khz / 1000u);  // Truncated whole-MHz value for range checks and SUBG.
    uint16_t freq_frac_khz = (uint16_t)(freq_khz % 1000u);

    // Optional third argument: TX power in dBm (LR2021 bands only). Range is band-specific and validated
    // in the per-band branches below. Defaults to 0 dBm.
    int32_t power_arg = kDefaultPowerDbm;
    bool power_specified = CPP_AT_HAS_ARG(2);
    if (power_specified) {
        CPP_AT_TRY_ARG2NUM(2, power_arg);
    }
    int8_t power_dbm = (int8_t)power_arg;

    // LRLF/LRHF key up the LR2021 over SPI; refuse while the interface is released (AT+LR_ENABLE=0).
    if ((args[0].compare("LRLF") == 0 || args[0].compare("LRHF") == 0) && !adsbee.LR2021IsEnabled()) {
        CPP_AT_ERROR("LR2021 interface disabled (AT+LR_ENABLE=0); LRLF/LRHF unavailable.");
    }

    // Dispatch on band, validating the frequency before keying up the radio.
    enum CwBand { kBandSubG, kBandLrLf, kBandLrHf };
    [[maybe_unused]] CwBand band;  // Always kBandLrHf in Release builds.
#ifdef ADSBEE_DEBUG_BUILD
    if (args[0].compare("SUBG") == 0) {
        if (freq_frac_khz != 0) {
            CPP_AT_ERROR("SUBG CW frequency must be a whole number of MHz.");
        }
        if (freq_mhz < kSubGMinMHz || freq_mhz > kSubGMaxMHz) {
            CPP_AT_ERROR("Frequency %u MHz out of range for SUBG (%u-%u MHz).", freq_mhz, kSubGMinMHz, kSubGMaxMHz);
        }
        // SUBG (CC1314) CW power comes from the SmartRF TX power table, not the dBm argument.
        if (power_specified) {
            CPP_AT_ERROR("Power argument not supported for SUBG; TX power is fixed at +12 dBm by the SmartRF TX power table.");
        }
        band = kBandSubG;
        if (!subg_radio.StartCWTest(freq_mhz)) {
            CPP_AT_ERROR("Failed to start CW on SUBG.");
        }
    } else if (args[0].compare("LRLF") == 0) {
        if (freq_khz < (uint32_t)kLrLfMinMHz * 1000u || freq_khz > (uint32_t)kLrLfMaxMHz * 1000u) {
            CPP_AT_ERROR("Frequency %u.%03u MHz out of range for LRLF (%u-%u MHz).", freq_mhz, freq_frac_khz,
                         kLrLfMinMHz, kLrLfMaxMHz);
        }
        if (power_arg < kLrLfMinPowerDbm || power_arg > kLrLfMaxPowerDbm) {
            CPP_AT_ERROR("Power %ld dBm out of range for LRLF (%ld to %ld dBm).", (long)power_arg,
                         (long)kLrLfMinPowerDbm, (long)kLrLfMaxPowerDbm);
        }
        band = kBandLrLf;
        if (!adsbee.lr2021.StartCwTone(/*use_hf_path=*/false, freq_hz, power_dbm)) {
            CPP_AT_ERROR("Failed to start CW on LRLF.");
        }
    } else
#endif
    if (args[0].compare("LRHF") == 0) {
        if (freq_khz < (uint32_t)kLrHfMinMHz * 1000u || freq_khz > (uint32_t)kLrHfMaxMHz * 1000u) {
            CPP_AT_ERROR("Frequency %u.%03u MHz out of range for LRHF (%u-%u MHz).", freq_mhz, freq_frac_khz,
                         kLrHfMinMHz, kLrHfMaxMHz);
        }
        if (power_arg < kLrHfMinPowerDbm || power_arg > kLrHfMaxPowerDbm) {
            CPP_AT_ERROR("Power %ld dBm out of range for LRHF (%ld to %ld dBm).", (long)power_arg,
                         (long)kLrHfMinPowerDbm, (long)kLrHfMaxPowerDbm);
        }
        band = kBandLrHf;
        if (!adsbee.lr2021.StartCwTone(/*use_hf_path=*/true, freq_hz, power_dbm)) {
            CPP_AT_ERROR("Failed to start CW on LRHF.");
        }
    } else {
        CPP_AT_ERROR("Unknown band '%s' (SUBG, LRLF, LRHF).", args[0].data());
    }

#ifdef ADSBEE_DEBUG_BUILD
    if (band == kBandSubG) {
        CPP_AT_PRINTF("Transmitting CW on %s at %u MHz. Press any key to stop.\r\n", args[0].data(), freq_mhz);
    } else
#endif
    {
        CPP_AT_PRINTF("Transmitting CW on %s at %u.%03u MHz, %d dBm. Press any key to stop.\r\n", args[0].data(),
                      freq_mhz, freq_frac_khz, power_dbm);
    }

    // Block until any key is received, petting the watchdog so we don't reset during transmission.
    char c;
    while (!iface_getc(SettingsManager::SerialInterface::kConsole, c)) {
        adsbee.FeedWatchdog();
    }

    // Stop the carrier and restore normal reception.
    bool restore_ok;
#ifdef ADSBEE_DEBUG_BUILD
    if (band == kBandSubG) {
        restore_ok = subg_radio.StopCWTest();
    } else
#endif
    {
        restore_ok = adsbee.lr2021.StopCwTone();
        restore_ok &= adsbee.Init();  // Re-apply the 1090 MHz receiver configuration.
    }

    // A keypress like Enter sends "\r\n" but only the first byte broke the loop above. Drain any
    // remaining buffered input (e.g. the trailing '\n') so it isn't parsed as a stray AT command.
    sleep_ms_blocking(10);  // Allow the rest of the key sequence to arrive.
    char drain_c;
    while (iface_getc(SettingsManager::SerialInterface::kConsole, drain_c)) {
    }

    // Report a failure to stop the carrier / restore reception instead of printing success, since the
    // device may be left in an unexpected RF state (e.g. carrier still up or receiver not restarted).
    if (!restore_ok) {
        CPP_AT_ERROR("Failed to stop CW carrier and restore normal reception.");
    }

    CPP_AT_SUCCESS();
}


// Formats an RSSI value in half-dB units (dBm * 2) as e.g. "-93.5" into buf. Both radios report in
// half-dB resolution or better, so this avoids float printf.
static const char* RssiHalfDbToStr(int16_t rssi_x2, char* buf, size_t buf_len) {
    uint16_t v = (uint16_t)(rssi_x2 < 0 ? -rssi_x2 : rssi_x2);
    snprintf(buf, buf_len, "%s%u.%u", rssi_x2 < 0 ? "-" : "", v / 2, (v % 2) * 5);
    return buf;
}

CPP_AT_CALLBACK(CommsManager::ATRxCWCallback) {
    if (op != '=') {
        CPP_AT_ERROR("Operator '%c' not supported.", op);
    }
    if (!(CPP_AT_HAS_ARG(0) && CPP_AT_HAS_ARG(1))) {
        CPP_AT_ERROR("Requires two arguments: AT+RX_CW=<band [SUBG LRLF LRHF]>,<freq_MHz>.");
    }
    uint16_t freq_mhz = 0;
    CPP_AT_TRY_ARG2NUM(1, freq_mhz);

    // LRLF/LRHF retune the LR2021 over SPI; refuse while the interface is released (AT+LR_ENABLE=0).
    if ((args[0].compare("LRLF") == 0 || args[0].compare("LRHF") == 0) && !adsbee.LR2021IsEnabled()) {
        CPP_AT_ERROR("LR2021 interface disabled (AT+LR_ENABLE=0); LRLF/LRHF unavailable.");
    }

    // Dispatch on band, validating the frequency before retuning the receiver.
    enum RxBand { kBandSubG, kBandLrLf, kBandLrHf } band;
    if (args[0].compare("SUBG") == 0) {
        if (freq_mhz < kSubGMinMHz || freq_mhz > kSubGMaxMHz) {
            CPP_AT_ERROR("Frequency %u MHz out of range for SUBG (%u-%u MHz).", freq_mhz, kSubGMinMHz, kSubGMaxMHz);
        }
        band = kBandSubG;
        if (!subg_radio.StartRssiScan(freq_mhz)) {
            CPP_AT_ERROR("Failed to start RSSI scan on SUBG.");
        }
    } else if (args[0].compare("LRLF") == 0) {
        if (freq_mhz < kLrLfMinMHz || freq_mhz > kLrLfMaxMHz) {
            CPP_AT_ERROR("Frequency %u MHz out of range for LRLF (%u-%u MHz).", freq_mhz, kLrLfMinMHz, kLrLfMaxMHz);
        }
        band = kBandLrLf;
        if (!adsbee.lr2021.StartRssiScan(/*use_hf_path=*/false, (uint32_t)freq_mhz * 1000000u)) {
            adsbee.Init();  // Don't leave the receiver half-configured.
            CPP_AT_ERROR("Failed to start RSSI scan on LRLF.");
        }
    } else if (args[0].compare("LRHF") == 0) {
        if (freq_mhz < kLrHfMinMHz || freq_mhz > kLrHfMaxMHz) {
            CPP_AT_ERROR("Frequency %u MHz out of range for LRHF (%u-%u MHz).", freq_mhz, kLrHfMinMHz, kLrHfMaxMHz);
        }
        band = kBandLrHf;
        if (!adsbee.lr2021.StartRssiScan(/*use_hf_path=*/true, (uint32_t)freq_mhz * 1000000u)) {
            adsbee.Init();  // Don't leave the receiver half-configured.
            CPP_AT_ERROR("Failed to start RSSI scan on LRHF.");
        }
    } else {
        CPP_AT_ERROR("Unknown band '%s' (SUBG, LRLF, LRHF).", args[0].data());
    }

    CPP_AT_PRINTF("Measuring RSSI on %s at %u MHz. Press any key to stop.\r\n", args[0].data(), freq_mhz);

    // Sample RSSI until any key is received, tracking in half-dB units (dBm * 2) so both radios
    // share one code path. Pet the watchdog so we don't reset while blocking the main loop.
    int16_t max_rssi_x2 = INT16_MIN;
    int16_t cur_rssi_x2 = INT16_MIN;
    bool have_sample = false;
    bool last_sample_valid = false;
    static constexpr uint32_t kRssiPrintIntervalMs = 1 * kMsPerSec;
    uint32_t last_print_timestamp_ms = get_time_since_boot_ms();
    char c;
    char cur_str[8], max_str[8];
    while (!iface_getc(SettingsManager::SerialInterface::kConsole, c)) {
        adsbee.FeedWatchdog();

        bool sample_valid = false;
        if (band == kBandSubG) {
            int8_t rssi_dbm = subg_radio.ReadRssiDbm();
            if (rssi_dbm != INT8_MIN) {  // INT8_MIN = RF core not actively receiving.
                cur_rssi_x2 = (int16_t)rssi_dbm * 2;
                sample_valid = true;
            }
        } else {
            LR2021::RssiInstRsp rsp;
            if (adsbee.lr2021.GetRssiInst(&rsp)) {
                cur_rssi_x2 = -(int16_t)rsp.rssi;  // 9-bit raw value; power (dBm) = -rssi / 2.
                sample_valid = true;
            }
        }
        last_sample_valid = sample_valid;
        if (sample_valid) {
            have_sample = true;
            if (cur_rssi_x2 > max_rssi_x2) {
                max_rssi_x2 = cur_rssi_x2;
            }
        }

        if (get_time_since_boot_ms() - last_print_timestamp_ms >= kRssiPrintIntervalMs) {
            if (have_sample) {
                // Show "n/a" rather than the last good value when the most recent read failed, so a receiver
                // that stopped reporting is visible instead of appearing frozen at its last reading.
                CPP_AT_PRINTF("RSSI: cur %s dBm, max %s dBm\r\n",
                              last_sample_valid ? RssiHalfDbToStr(cur_rssi_x2, cur_str, sizeof(cur_str)) : "n/a",
                              RssiHalfDbToStr(max_rssi_x2, max_str, sizeof(max_str)));
            } else {
                CPP_AT_PRINTF("RSSI: no valid samples yet.\r\n");
            }
            last_print_timestamp_ms = get_time_since_boot_ms();
        }
    }

    // Restore normal reception: SUBG retunes and restarts packet RX; the LR2021 paths are fully
    // reconfigured for 1090 MHz OOK reception by adsbee.Init() (mirrors the TX_CW restore).
    bool restore_ok = (band == kBandSubG) ? subg_radio.StopRssiScan() : adsbee.Init();

    // A keypress like Enter sends "\r\n" but only the first byte broke the loop above. Drain any
    // remaining buffered input (e.g. the trailing '\n') so it isn't parsed as a stray AT command.
    sleep_ms_blocking(10);  // Allow the rest of the key sequence to arrive.
    char drain_c;
    while (iface_getc(SettingsManager::SerialInterface::kConsole, drain_c)) {
    }

    if (!restore_ok) {
        CPP_AT_ERROR("Failed to restore normal reception.");
    }

    if (band == kBandSubG && subg_radio.rssi_scan_rx_restart_count > 0) {
        // The RX command ended (false sync / RX buffer error, typically under a strong carrier) and had to be
        // re-armed to keep RSSI live. Report it for bench characterization.
        CPP_AT_PRINTF("Rx restarts during scan: %lu\r\n", (unsigned long)subg_radio.rssi_scan_rx_restart_count);
    }

    if (have_sample) {
        CPP_AT_PRINTF("Max RSSI: %s dBm\r\n", RssiHalfDbToStr(max_rssi_x2, max_str, sizeof(max_str)));
    } else {
        CPP_AT_PRINTF("No valid RSSI samples recorded.\r\n");
    }
    CPP_AT_SUCCESS();
}
#endif

const CppAT::ATCommandDef_t at_command_list[] = {
    {.command = "ASTERIX_SAC_SIC",
     .min_args = 0,
     .max_args = 2,
     .help_string = "AT+ASTERIX_SAC_SIC=<sac>,<sic>\r\n\tSet the ASTERIX System Area Code and System Identification "
                    "Code (0-255 each) sent in every ASTERIX record.\r\n\tAT+ASTERIX_SAC_SIC?\r\n\tQuery them.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATASTERIXSACSICCallback, comms_manager)},
    {.command = "BAUD_RATE",
     .min_args = 0,
     .max_args = 2,
     .help_string = "AT+BAUD_RATE=GNSS_UART,<baud [4800-115200]>\r\n\tSet the GNSS UART baud rate, default 115200. A "
                    "u-blox MAX-M10 is switched to it; set a GENERIC module's own rate (most power up at 9600). "
                    "Persists after AT+SETTINGS=SAVE.\r\n\t"
                    "AT+BAUD_RATE=CONSOLE,<baud [9600-3000000]>\r\n\tChange the console baud rate (within 2%, "
                    "e.g. 57600, 115200). Prints OK at the old rate, then switches and sends \"UU\". Through the "
                    "ADSBee 1421 Programmer, keep the port open and wait for OK before the next command. Persists only "
                    "after AT+SETTINGS=SAVE. Boot default is 1000000; AT+SETTINGS=RESET restores it. A break on the "
                    "console RX line gets \"UU\" at the current rate.\r\n\t"
                    "AT+BAUD_RATE?\r\n\tQuery the current console and GNSS UART baud rates.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATBaudRateCallback, comms_manager)},
    {.command = "BOOTLOADER_PIN",
     .min_args = 0,
     .max_args = 3,
     .help_string =
         "AT+BOOTLOADER_PIN=<enabled [1,0]>,<password>[,DRYRUN]\r\n\tEnable (1, factory default) or disable (0) the "
         "ROM bootloader backdoor in the CCFG flash: SYNC high while RESET_N is pulsed low starts the CC1314 ROM UART "
         "bootloader. Takes effect at the next reset and persists across power cycles. <password> is DEADBEE, "
         "required for every set form (DRYRUN too) so the CCFG is only written on purpose. WARNING: with 0, the "
         "ADSBee 1421 Programmer and other SYNC-based tools can no longer enter the bootloader to reflash the "
         "module; the only ways back are AT+BOOTLOADER_PIN=1,DEADBEE from the running firmware, or JTAG. Flashing "
         "an image writes that image's CCFG (enabled in every release). DRYRUN shows the change without writing "
         "flash.\r\n\tAT+BOOTLOADER_PIN?\r\n\tQuery the live CCFG setting (no password; also in "
         "AT+SETTINGS?JSON).\r\n\tBOOTLOADER_PIN=<enabled>",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATBootloaderPinCallback, comms_manager)},
    {.command = "CONFIG_HASH",
     .min_args = 0,
     .max_args = 0,
     .help_string =
         "AT+CONFIG_HASH?\r\n\tPrint hashes of the settings, the CCFG and the firmware, to check that a unit "
         "matches another one.\r\n\tCONFIG_HASH=<hash of SETTINGS_FLEET, CCFG_CC1314 and FIRMWARE>\r\n\t"
         "SETTINGS_FLEET leaves out per-unit settings (receiver position); SETTINGS_FULL covers all settings. "
         "FIRMWARE is the hash of the FIRMWARE_<processor> lines. Settings are hashed as running, saved or not. "
         "Expected firmware and CCFG values: the .hashes.txt file of a release, or "
         "firmware/scripts/firmware_hashes.py.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATConfigHashCallback, comms_manager)},
    {.command = "DEVICE_INFO",
     .min_args = 0,
     .max_args = 5,  // TODO: check this value.
     .help_string = "AT+DEVICE_INFO?\r\n\tQuery device information.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATDeviceInfoCallback, comms_manager)},
    {.command = "FILTER_ALTITUDE_FT",
     .min_args = 0,
     .max_args = 3,
     .help_string = "AT+FILTER_ALTITUDE_FT=<mode>,<a_ft>,<b_ft>\r\n\tLeave aircraft outside an altitude band out of aircraft "
                    "reports (aircraft JSON, GDL90, MAVLink, CSBee). mode: OFF, ABOVE (at or above a), BELOW (at or below "
                    "a), BETWEEN (a to b) or NEAR_RX (within a ft above or below the receiver, see AT+RX_POSITION; "
                    "filters nothing without a receiver altitude), any case. Altitudes are -2000 to 100000 ft; "
                    "aircraft altitude is barometric, else GNSS. Aircraft with no known altitude are always kept. Raw "
                    "packets (Raw, Beast, MLAT) are never filtered. Empty arguments keep their value. Default: "
                    "OFF,0,10000.\r\n\t"
                    "AT+FILTER_ALTITUDE_FT?\r\n\tQuery the mode and its altitudes.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATFilterAltitudeFtCallback, comms_manager)},
    {.command = "FILTER_DISTANCE_NM",
     .min_args = 0,
     .max_args = 2,
     .help_string = "AT+FILTER_DISTANCE_NM=<enabled [0 1]>,<distance_nm>\r\n\tLeave aircraft farther than distance_nm "
                    "nautical miles (0.1 to 10000.0, 0.1 nm steps) from the receiver out of aircraft reports (aircraft JSON, GDL90, MAVLink, CSBee). Raw "
                    "packets (Raw, Beast, MLAT) are never filtered. Aircraft at an unknown distance (no position yet, or "
                    "no receiver position, see AT+RX_POSITION) are always kept. Default: 0,100.0 (off).\r\n\t"
                    "AT+FILTER_DISTANCE_NM?\r\n\tQuery whether the filter is enabled and its distance.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATFilterDistanceNMCallback, comms_manager)},
    {.command = "GNSS",
     .min_args = 0,
     .max_args = 3,
     .help_string = "AT+GNSS=enable: <0|1>[, type: <NONE|GENERIC|UBX_MIA>[,notify: <0|1>]]\r\n\tEnable or disable the "
                    "GNSS receiver on pads 12 (TX), 13 (RX) and 14 (PPS), optionally select the GNSS type, and enable "
                    "GNSS_FIX log messages for when the GNSS fix becomes valid or invalid. Notify defaults to off. "
                    "Notifications are INFO-level log messages: they only appear on the console with AT+LOG_LEVEL=INFO. "
                    "Poll AT+GNSS_FIX? to read the fix programmatically. Type is optional, when not present the last "
                    "configured type is reused, default is NONE; GNSS cannot be enabled while the saved type is NONE. "
                    "Persists after AT+SETTINGS=SAVE.\r\n\tAT+GNSS?\r\n\tQuery the GNSS system state, type, and "
                    "notification setting",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATGNSSCallback, comms_manager)},
    {.command = "GNSS_FIX",
     .min_args = 0,
     .max_args = 0,
     .help_string = "AT+GNSS_FIX?\r\n\tReturn fix validity, latitude and longitude in degrees, altitude in feet, "
                    "heading in degrees true, groundspeed in knots, active satellites, UTC time, PPS count "
                    "since the last GNSS enable or disable operation, then four fields of GNSS time on the MLAT counter "
                    "as on the ADSBee 1090 (always 0,0.000,0,0 on the m1421).",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATGNSSFixCallback, comms_manager)},
    {.command = "LED_BLINK",
     .min_args = 2,
     .max_args = 4,
     .help_string = "AT+LED_BLINK=<duration_ms>,<led>[,<led>...]\r\n\tForce one or more LEDs (1090, SUBG, or ALL) "
                    "solid ON for duration_ms (1-60000) then off.\r\n\tBypasses AT+LED_ENABLE; intended for test "
                    "fixtures. Returns immediately.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATLEDBlinkCallback, comms_manager)},
    {.command = "LED_ENABLE",
     .min_args = 0,
     .max_args = 1,
     .help_string = "AT+LED_ENABLE=<enabled>\r\n\tEnable or disable the hardware status/activity "
                    "LEDs.\r\n\tAT+LED_ENABLE?\r\n\tQuery whether the hardware LEDs are enabled.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATLEDEnableCallback, comms_manager)},
    {.command = "LOG_LEVEL",
     .min_args = 0,
     .max_args = 1,
     .help_string =
         "AT+LOG_LEVEL=<log_level [SILENT ERRORS WARNINGS INFO]>\r\n\tSet how much stuff gets printed to the "
         "console.\r\n\t",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATLogLevelCallback, comms_manager)},
    {.command = "LR_ENABLE",
     .min_args = 0,
     .max_args = 1,
     .help_string =
         "AT+LR_ENABLE=<enabled [1,0]>\r\n\t1 (default): the CC1314 drives the LR2021 1090MHz radio "
         "(reception per AT+RX_ENABLE).\r\n\t0: release the LR2021 bus to an external host: the radio is "
         "held in reset and the CC1314-side pins are parked hi-Z (NSS pulled up; RESET/SCLK/PICO pulled "
         "down); 1090MHz reception stops. RX_ENABLE / R1090_* settings are remembered and take effect on "
         "re-enable. Takes effect immediately; persist with AT+SETTINGS=SAVE.\r\n\t"
         "AT+LR_ENABLE?\r\n\tLR_ENABLE=<enabled>\r\n\tQuery whether the LR2021 interface is enabled.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATLREnableCallback, comms_manager)},
    {.command = "MAVLINK_ID",
     .min_args = 0,
     .max_args = 2,
     .help_string = "AT+MAVLINK_ID=<system_id>,<component_id>\r\n\tSet the MAVLink system and component IDs.\r\n\t"
                    "AT+MAVLINK_ID?\r\n\tQuery the MAVLink system and component IDs.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATMAVLINKIDCallback, comms_manager)},
    {.command = "PROTOCOL_OUT",
     .min_args = 0,
     .max_args = 2,
     .help_callback = CPP_AT_BIND_MEMBER_HELP_CALLBACK(CommsManager::ATProtocolOutHelpCallback, comms_manager),
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATProtocolOutCallback, comms_manager)},
    {.command = "REBOOT",
     .min_args = 0,
     .max_args = 0,
     .help_string = "REBOOT\r\n\tReboots the device.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATRebootCallback, comms_manager)},
    {.command = "R1090_GAIN",
     .min_args = 0,
     .max_args = 1,
     .help_string = "AT+R1090_GAIN=<gain_step [0=auto, 1-15, 13=max; default AUTO]>\r\n\tSet the 1090MHz LF-frontend AGC "
                    "gain. AUTO is the AGC in DF17 and step 13 in MODE_S.\r\n\tAT+R1090_GAIN?\r\n\tQuery the current gain.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATR1090GainCallback, comms_manager)},
    {.command = "R1090_PREAMBLE",
     .min_args = 0,
     .max_args = 1,
     .help_string = "AT+R1090_PREAMBLE=<mode [MODE_S DF17]>\r\n\tSet the 1090MHz Mode S receiver mode. MODE_S "
                    "(default): every downlink format, -90 to 0 dBm. DF17: DF17 frames only.\r\n\t"
                    "AT+R1090_PREAMBLE?\r\n\tQuery the current preamble mode.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATR1090PreambleCallback, comms_manager)},
    {.command = "SUBG_RSSI",
     .min_args = 0,
     .max_args = 2,
     .help_string = "AT+SUBG_RSSI=<samples>[,<spacing_us>]\r\n\tBench (t-1909): CC1314 RSSI of the running sub-GHz "
                    "receiver (no retune): mean/p10/p50/p90, plus PWRCTL and CCFG MODE_CONF (DC-DC state).",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATSubgRssiCallback, comms_manager)},
    {.command = "OOK_THR",
     .min_args = 0,
     .max_args = 1,
     .help_string = "AT+OOK_THR=<dB [-138..-11] | OFF>\r\n\tBench (t-1860): override the LR2021 OOK detection threshold "
                    "(datasheet 22.1); not saved.\r\n\tAT+OOK_THR?\r\n\tOverride, chip default, final, noise, PRAM state.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATOokThresholdCallback, comms_manager)},
    {.command = "LR_REG",
     .min_args = 0,
     .max_args = 4,
     .help_string = "AT+LR_REG=<simo 0|2>[,<workaround 0..3>[,<pram 0|1>[,<cal mask>]]]\r\n\tBench (t-1879): LR2021 on its LDOs (0) or "
                    "SIMO DC-DC (2), Semtech's host DC-DC workaround, Semtech's PRAM; not saved.\r\n\tAT+LR_REG?\r\n\t"
                    "Choice, whether it applied, PRAM state, regulator registers, noise.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATLrRegCallback, comms_manager)},
    {.command = "LR_DCDC",
     .min_args = 0,
     .max_args = 4,
     .help_string = "AT+LR_DCDC=<rise>,<fall>,<freq_kHz>,<bit13>\r\n\tBench (t-1879): SIMO switcher settings used by "
                    "AT+LR_REG workaround 3.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATLrDcdcCallback, comms_manager)},
    {.command = "LR_SCAN",
     .min_args = 3,
     .max_args = 4,
     .help_string = "AT+LR_SCAN=<start_kHz>,<stop_kHz>,<step_kHz>[,<samples>]\r\n\tBench (t-1879): LR2021 noise floor "
                    "against frequency on the 1090 path with the AT+LR_REG regulator choice.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATLrScanCallback, comms_manager)},
    {.command = "R1090_RX_BOOST",
     .min_args = 0,
     .max_args = 1,
     .help_string = "AT+R1090_RX_BOOST=<boost [0=off, 1-7, 7=max]>\r\n\tSet the 1090MHz LF RX path boost "
                    "level.\r\n\tAT+R1090_RX_BOOST?\r\n\tQuery the current boost level.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATR1090RxBoostCallback, comms_manager)},
    {.command = "RX_ENABLE",
     .min_args = 0,
     .max_args = 3,
     .help_callback = CPP_AT_BIND_MEMBER_HELP_CALLBACK(CommsManager::ATRxEnableHelpCallback, comms_manager),
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATRxEnableCallback, comms_manager)

    },
    {.command = "RX_POSITION",
     .min_args = 0,
     .max_args = 8,
     .help_callback = ATRxPositionHelpCallback,
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATRxPositionCallback, comms_manager)},
    {.command = "RX_STATS",
     .min_args = 0,
     .max_args = 1,
     .help_string = "AT+RX_STATS?\r\n\tQuery LR2021 OOK Rx stats (pkt_rx, crc_error, len_error, pbl_det, sync_ok, "
                    "sync_fail, timeout) plus health counters (fifo_full, q_ovf, bitflips_fixed, "
                    "uat_rx_restarts, uat_setlen_errs = failed CMD_PROP_SET_LEN commands, "
                    "max_loop_us = longest main loop iteration, max_lr2021_us = longest single "
                    "LR2021 update call, drain_max_us = longest complete async RX FIFO drain, "
                    "irq_* = IRQ-paced FIFO drain chain diagnostics (chains started / edges skipped busy / edges "
                    "skipped no-slot / back-to-back restarts / wedge timeouts / chain errors / thread-assisted "
                    "frame posts; irq_kept_reads = main loop drains the chain took over after their FIFO read, "
                    "which is kept), tx_stalls / tx_drops / tx_ring_hw = "
                    "console TX ring waits, dropped writes and peak occupancy in bytes; *_cyc = CPU cycles at "
                    "48 MHz, exact up to 349 ms: parse max per capture, decode max per packet, main loop "
                    "max/avg; cpu_1090_pm = per mille of main loop time in the 1090 receive and decode path; "
                    "cfg_perrs = receiver config attempts the LR2021 answered with CMD_PERR, each followed by "
                    "a hard reset and a retry of the same config; rx_cfg_error = 1 while the selected config "
                    "is rejected and the 1090 MHz receiver is down; mlat_* = packets given an "
                    "MLAT timestamp, packets left without one by reason (read with more packets than sync edges / "
                    "more edges than packets / read never paired: IRQ-paced or FIFO overflow), sync edges without "
                    "a packet, edges dropped, capture ring overflows, time base restarts, latch clears started late "
                    "/ run between sweep frames / that did not end in time); two_bit_found = extended squitters "
                    "with a two bit fix, before the track check; fixed_* = frames accepted after a one or two bit "
                    "fix (es = extended squitter, ap = address parity reply); fixes_rejected = fixes turned down "
                    "by the track checks; fixes_skipped = searches skipped under load or over the 250/s limit."
                    "\r\n\tAT+RX_STATS=RESET\r\n\t"
                    "Reset all Rx stats counters.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATRxStatsCallback, comms_manager)},
    {.command = "SETTINGS",
     .min_args = 0,
     .max_args = 3,
     .help_string = "Load, save, or reset nonvolatile settings. LOAD reads the saved settings from flash and applies "
                    "them as at boot (none need a reboot); the OK comes before a saved console baud rate takes "
                    "effect. RESET restores defaults and writes them to flash.\r\n\tAT+SETTINGS=<op [LOAD SAVE RESET]>\r\n\t"
                    "Display nonvolatile settings.\r\n\tAT+SETTINGS?\r\n\t+SETTINGS=...\r\n\tDump settings in AT "
                    "command format.\r\n\tAT+SETTINGS?DUMP\r\n\t+SETTINGS=...\r\n\tDump settings as a "
                    "single-line JSON object keyed by AT command, plus the read-only live BOOTLOADER_PIN "
                    "state.\r\n\tAT+SETTINGS?JSON\r\n\tSETTINGS={...}",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATSettingsCallback, comms_manager)},
    {.command = "SUBG_MODE",
     .min_args = 0,
     .max_args = 1,
     .help_string = "AT+SUBG_MODE=<mode [UAT_RX UAT_RX_NO_UPLINK ADSL_RX_868_2 ADSL_RX_868_4]>\r\n\tSet the Sub-GHz "
                    "receiver protocol mode. UAT_RX receives 978MHz UAT ADS-B and ground uplink messages; "
                    "UAT_RX_NO_UPLINK receives ADS-B only (uplink sync word disabled at the RF core). ADSL_RX_868_2 and "
                    "ADSL_RX_868_4 receive ADS-L on 868.2 or 868.4 MHz. Takes effect immediately; persist with "
                    "AT+SETTINGS=SAVE.\r\n\tAT+SUBG_MODE?\r\n\tQuery the current mode.",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATSubGRxModeCallback, comms_manager)},
#ifdef HARDWARE_UNIT_TESTS
    {.command = "TEST",
     .min_args = 0,
     .max_args = 1,
     .help_string = "Run hardware self-tests. Reception resumes as configured afterwards. "
                    "Unavailable while AT+LR_ENABLE=0.",
     .callback = ATTestCallback},
    {.command = "TX_CW",
     .min_args = 2,
     .max_args = 3,
#ifdef ADSBEE_DEBUG_BUILD
     .help_string = "AT+TX_CW=<band [SUBG LRLF LRHF]>,<freq_MHz>[,<power_dBm>]\r\n\tTransmit an unmodulated CW "
                    "carrier until a key is pressed.\r\n\tSUBG=CC1314 (whole MHz only), LRLF/LRHF=LR2021 low/high band "
                    "(fractional MHz accepted, 1 kHz resolution, e.g. 2400.1). Power "
                    "(default 0 dBm) applies to LR2021 bands only: LRLF -9..22 dBm, LRHF -19..12 dBm.\r\n\tSUBG "
                    "power is fixed at +12 dBm by the SmartRF TX power table; a power argument is an error.",
#else
     .help_string = "AT+TX_CW=LRHF,<freq_MHz>[,<power_dBm>]\r\n\tTransmit an unmodulated CW carrier on the LR2021 "
                    "high band (1900-2700 MHz, fractional MHz accepted, e.g. 2400.1) until a key is pressed. Power "
                    "-19..12 dBm, default 0 dBm.\r\n\tRelease builds: LRHF only (SUBG and LRLF need a Debug build).",
#endif
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATTxCWCallback, comms_manager)},
    {.command = "RX_CW",
     .min_args = 2,
     .max_args = 2,
     .help_string = "AT+RX_CW=<band [SUBG LRLF LRHF]>,<freq_MHz>\r\n\tTune the selected receiver and continuously "
                    "measure instantaneous RSSI, printing current/max about once per second. Press any key to stop; "
                    "prints the max RSSI in dBm and restores normal reception.\r\n\tSUBG=CC1314 (718-1054 MHz), "
                    "LRLF/LRHF=LR2021 low/high band (150-1100 / 1900-2700 MHz).",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATRxCWCallback, comms_manager)},
#endif
    {.command = "UPTIME",
     .min_args = 0,
     .max_args = 0,
     .help_string = "AT+UPTIME?\r\n\tQuery the time since boot in seconds.\r\n\tUPTIME=<uptime_sec>",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATUptimeCallback, comms_manager)},
    {.command = "WATCHDOG",
     .min_args = 0,
     .max_args = 1,
     .help_string = "Set the watchdog timeout, in seconds, 0-65535. 0 = watchdog disabled, 65535 = "
                    "18.2hrs.\r\n\tAT+WATCHDOG=<timeout_sec>\r\n\tTest watchdog by blocking for timeout_sec+1 "
                    "seconds.\r\n\tAT+WATCHDOG=TEST",
     .callback = CPP_AT_BIND_MEMBER_CALLBACK(CommsManager::ATWatchdogCallback, comms_manager)},
};
const uint16_t at_command_list_num_commands = sizeof(at_command_list) / sizeof(at_command_list[0]);

bool CommsManager::UpdateAT() {
    static char stdio_at_command_buf[kATCommandBufMaxLen + 1];
    static uint16_t stdio_at_command_buf_len = 0;
    // Check for new AT commands from STDIO. Process up to one line per loop.
    char c;
    bool got_a_symbol = iface_getc(SettingsManager::SerialInterface::kConsole, c);
    while (got_a_symbol) {
        stdio_at_command_buf[stdio_at_command_buf_len] = c;
        stdio_at_command_buf_len++;
        stdio_at_command_buf[stdio_at_command_buf_len] = '\0';
        if (stdio_at_command_buf_len >= kATCommandBufMaxLen) {
            CONSOLE_ERROR("CommsManager::UpdateAT", "AT command buffer overflow.");
            stdio_at_command_buf_len = 0;
            stdio_at_command_buf[stdio_at_command_buf_len] = '\0';  // clear command buffer
        }
        if (c == '\n') {
            // Ignore blank lines (bare Enter / stray CR-LF) instead of handing them to cppAT, which would print an
            // "Unable to find AT prefix" error. Terminals (and the web console) send a bare newline as the
            // "press any key" keystroke that stops AT+RX_CW / AT+TX_CW, and it should otherwise be silent.
            if (strspn(stdio_at_command_buf, " \t\r\n") != stdio_at_command_buf_len) {
                at_parser_.ParseMessage(std::string_view(stdio_at_command_buf));
            }
            stdio_at_command_buf_len = 0;
            stdio_at_command_buf[stdio_at_command_buf_len] = '\0';  // clear command buffer
        }
        got_a_symbol = iface_getc(SettingsManager::SerialInterface::kConsole, c);
    }

    return true;
}