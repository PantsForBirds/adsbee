#pragma once

#include <cstdio>
#include <string_view>

#include "geo_utils.hh"  // FormatAWBDeg.
#include "gnss/nmea_parser.hh"
#include "settings/gnss_settings_options.hh"

// AT+GNSS and AT+GNSS_FIX? pieces both products share, so the commands read the same on each.

/**
 * Parses AT+GNSS=<0|1>[,<NONE|GENERIC|UBX_MIA>[,<0|1>]]. Without a type, the saved type is kept; enabling with a saved
 * type of NONE is refused. notify defaults to 0.
 * @param[in] saved_type The receiver type in the settings.
 * @retval nullptr if the arguments are valid, otherwise the error message.
 */
inline const char* ParseATGNSSArgs(const std::string_view args[], uint16_t num_args,
                                   GNSSSettingsOptions::GNSSReceiverType saved_type, bool& enabled,
                                   GNSSSettingsOptions::GNSSReceiverType& type, bool& notify) {
    auto has_arg = [&](uint16_t i) { return num_args > i && !args[i].empty(); };
    if (!has_arg(0)) return "Requires AT+GNSS=<0|1>[,<NONE|GENERIC|UBX_MIA>[,<0|1>]].";
    if (args[0] != "0" && args[0] != "1") return "GNSS enable must be 0 or 1.";
    enabled = args[0] == "1";
    type = saved_type;
    if (has_arg(1)) {
        if (!GNSSSettingsOptions::GNSSReceiverTypeFromStr(args[1], type)) {
            return "GNSS type must be NONE, GENERIC, or UBX_MIA.";
        }
    } else if (enabled && type == GNSSSettingsOptions::kGNSSReceiverNone) {
        return "Cannot enable GNSS while the saved type is NONE; specify GENERIC or UBX_MIA.";
    }
    notify = false;
    if (has_arg(2)) {
        if (args[2] != "0" && args[2] != "1") return "GNSS notify must be 0 or 1.";
        notify = args[2] == "1";
    }
    return nullptr;
}

/**
 * The fields AT+GNSS_FIX? and the fix notification start with:
 * <valid>,<lat_deg>,<lon_deg>,<altitude_ft>,<heading_deg>,<speed_kts>,<satellites>,<HH:MM:SS UTC>,<pps_count>
 * @retval snprintf's return value.
 */
inline int FormatGNSSFixFields(char* buf, size_t size, bool valid, const NMEAParser::GNSSFix& fix,
                               uint32_t pps_count) {
    char utc_time[9] = "--:--:--";
    if (fix.utc_time_valid) {
        snprintf(utc_time, sizeof(utc_time), "%02u:%02u:%02u", fix.utc_hour % 100u, fix.utc_minute % 100u,
                 fix.utc_second % 100u);
    }
    char lat_str[kAWBDegStrMaxLen], lon_str[kAWBDegStrMaxLen];
    FormatAWBDeg(lat_str, sizeof(lat_str), fix.latitude_awb, 6);
    FormatAWBDeg(lon_str, sizeof(lon_str), fix.longitude_awb, 6);
    return snprintf(buf, size, "%d,%s,%s,%ld,%.1f,%ld,%u,%s,%lu", valid, lat_str, lon_str,
                    static_cast<long>(fix.altitude_ft), static_cast<double>(fix.heading_deg),
                    static_cast<long>(fix.speed_kts), static_cast<unsigned int>(fix.num_satellites), utc_time,
                    static_cast<unsigned long>(pps_count));
}

// Buffer size for FormatGNSSFixFields.
static constexpr size_t kGNSSFixFieldsMaxLen = 96;
