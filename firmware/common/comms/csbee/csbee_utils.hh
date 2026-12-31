#pragma once
#include "aircraft_dictionary.hh"
#include "macros.hh"
#include "stdio.h"

// CSBee protocol version reported in #S; the datasheets' "CSBee Protocol Version History" lists what each one changed.
// 3: is_non_transponder (#A), UAT address qualifier (#U), is_utc_coupled (#U), ADS-L Message (#L), Remote ID Message
// (#R). Firmware before #L/#R wrote the version 3 format but reported 2, so no device ever reported 3 without them.
const uint16_t kCSBeeProtocolVersion = 3;

const uint16_t kCSBeeMessageStrMaxLen = 200;
const uint16_t kCRCMaxNumChars = 4;  // 16 bits = 4 hex characters.
const uint16_t kEOLNumChars = 2;

/**
 * Dumps an Aircraft object into a string buffer in CSBee format. String buffer must be of length
 * kCSBeeMessageStrMaxLen.
 * @param[out] message_buf Character array to write into.
 * @param[in] aircraft Aircraft object to dump the contents of.
 * @retval Number of characters written to the string buffer, or a negative value if something went wrong.
 */
inline int16_t WriteCSBeeModeSAircraftMessageStr(char message_buf[], const ModeSAircraft& aircraft) {
    // #A:ICAO,FLAGS,CALL,SQ,LAT,LON,ALT_BARO,TRACK,VELH,VELV,SIGS,SIGQ,FPS,NICNAC,ALT_GEO,ECAT,CRC\r\n

    // Build up squawk string.
    char squawk_str[5] = "?";  // Squawk is 4 digits, so 4 characters plus null terminator.
    if (aircraft.squawk != ADSBTypes::kSquawkCodeNotYetReceived) {
        snprintf(squawk_str, sizeof(squawk_str), "%04u", static_cast<unsigned>(aircraft.squawk % 10000));
    }

    // Build up NICNAC bitfield.
    uint16_t nicnac = 0;
    nicnac |= ((aircraft.surveillance_integrity_level & 0b11) << 14);            // SIL bitfield.
    nicnac |= ((aircraft.geometric_vertical_accuracy & 0b11) << 12);             // GVA bitfield
    nicnac |= ((aircraft.navigation_accuracy_category_position & 0b1111) << 8);  // NAC_p bitfield.
    nicnac |= ((aircraft.navigation_accuracy_category_velocity & 0b111) << 5);   // NAC_v bitfield.
    nicnac |= ((aircraft.navigation_integrity_category_baro & 0b1) << 4);        // NIC_baro bitfield.
    nicnac |= ((aircraft.navigation_integrity_category & 0b1111));               // NIC bitfield.

    // Build up ACDIMS bitfield.
    uint32_t acdims = (aircraft.system_design_assurance & 0b11);
    acdims |= (aircraft.width_m & 0b1111111) << 2;
    acdims |= (aircraft.length_m & 0b1111111) << 9;
    acdims |= (static_cast<int8_t>(aircraft.gnss_antenna_offset_right_of_reference_point_m) << 16);
    acdims |= (static_cast<int8_t>(0) << 24);

    char lat_str[kAWBDegStrMaxLen], lon_str[kAWBDegStrMaxLen];
    FormatAWBDeg(lat_str, sizeof(lat_str), aircraft.latitude_awb, 5);
    FormatAWBDeg(lon_str, sizeof(lon_str), aircraft.longitude_awb, 5);

    int16_t num_chars =  // Print everything except CRC into string buffer.
        snprintf(message_buf, kCSBeeMessageStrMaxLen - kCRCMaxNumChars - 1,
#if defined(ON_PICO) || defined(ON_HOST)
                 "#A:%06X,"  // ICAO, e.g. 3C65AC
                 "%X,"       // FLAGS, e.g. 123F35648
                 "%s,"       // CALL, e.g. N61ZP
                 "%s,"       // SQUAWK, e.g. 7232
                 "%d,"       // ECAT, e.g. 14
                 "%s,"       // LAT, e.g. 57.57634
                 "%s,"       // LON, e.g. 17.59554
                 "%d,"       // BARO_ALT, e.g. 5000
                 "%d,"       // GNSS_ALT, e.g. 5000
                 "%.0f,"     // DIR, e.g. 35
                 "%d,"       // SPEED, e.g. 464
                 "%d,"       // BARO_VRATE, e.g. -1344
                 "%d,"       // GNSS_VRATE, e.g. -1344
                 "%X,"       // NICNAC, e.g. 31BE89F2
                 "%X,"       // ACDIMS, e.g. 31BE89F2
                 "%d,"       // VERSION
                 "%d,"       // SIGS, e.g. -92
                 "%d,"       // SIGQ, e.g. 2
                 "%d,"       // SFPS, e.g. 3
                 "%d,",      // ESFPS, e.g. 5
#else
                 // ESP32 and TI require 32-bit values to be formatted as "long" types.
                 "#A:%06lX,"  // ICAO, e.g. 3C65AC
                 "%lX,"       // FLAGS, e.g. 123F35648
                 "%s,"        // CALL, e.g. N61ZP
                 "%s,"        // SQUAWK, e.g. 7232
                 "%d,"        // ECAT, e.g. 14
                 "%s,"        // LAT, e.g. 57.57634
                 "%s,"        // LON, e.g. 17.59554
                 "%ld,"       // BARO_ALT, e.g. 5000
                 "%ld,"       // GNSS_ALT, e.g. 5000
                 "%.0f,"      // DIR, e.g. 35
                 "%ld,"       // SPEED, e.g. 464
                 "%ld,"       // BARO_VRATE, e.g. -1344
                 "%ld,"       // GNSS_VRATE, e.g. -1344
                 "%X,"        // NICNAC, e.g. 31BE89F2
                 "%lX,"       // ACDIMS, e.g. 31BE89F2
                 "%d,"        // VERSION
                 "%d,"        // SIGS, e.g. -92
                 "%d,"        // SIGQ, e.g. 2
                 "%d,"        // SFPS, e.g. 3
                 "%d,",       // ESFPS, e.g. 5
#endif
                 Aircraft::UIDToICAOAddress(aircraft.GetUID()),   // ICAO and address qualifier, as for UAT
                 aircraft.flags,                                  // FLAGS
                 aircraft.callsign,                               // CALL
                 squawk_str,                                      // SQUAWK
                 aircraft.emitter_category,                       // ECAT
                 lat_str,                                         // LAT
                 lon_str,                                         // LON
                 aircraft.baro_altitude_ft,                       // BARO_ALT
                 aircraft.gnss_altitude_ft,                       // GNSS_ALT
                 aircraft.direction_deg,                          // DIR
                 aircraft.speed_kts,                              // SPEED
                 aircraft.baro_vertical_rate_fpm,                 // BARO_VRATE
                 aircraft.gnss_vertical_rate_fpm,                 // GNSS_VRATE
                 nicnac,                                          // NICNAC
                 acdims,                                          // ACDIMS
                 aircraft.adsb_version,                           // VERSION
                 aircraft.last_message_signal_strength_dbm,       // SIGS
                 aircraft.last_message_signal_quality_db,         // SIGQ
                 aircraft.metrics.valid_squitter_frames,          // SFPS
                 aircraft.metrics.valid_extended_squitter_frames  // ESFPS
        );
    if (num_chars < 0) return num_chars;  // Check if snprintf call got busted.

    // Append a CRC.
    uint16_t crc = CalculateCRC16((uint8_t*)message_buf, num_chars);
    uint16_t crc_num_chars = snprintf(message_buf + num_chars, kCRCMaxNumChars + kEOLNumChars + 1, "%X\r\n",
                                      crc);  // Add CRC to the message buffer.

    return num_chars + crc_num_chars;
}

/**
 * Dumps an Aircraft object into a string buffer in CSBee format. String buffer must be of length
 * kCSBeeMessageStrMaxLen.
 * @param[out] message_buf Character array to write into.
 * @param[in] aircraft Aircraft object to dump the contents of.
 * @retval Number of characters written to the string buffer, or a negative value if something went wrong.
 */
inline int16_t WriteCSBeeUATAircraftMessageStr(char message_buf[], const UATAircraft& aircraft) {
    // #U:ICAO,FLAGS,CALL,SQUAWK,ECAT,LAT,LON,ALT_BARO,ALT_GEO,DIR,VELH,BARO_VELV,GNSS_VELV,SIGS,SIGQ,SFPS,ESFPS,SYSINFO,CRC\r\n

    // Build squawk string.
    char squawk_str[5] = "?";  // Default to "????" if squawk code hasn't been received yet.
    if (aircraft.squawk != ADSBTypes::kSquawkCodeNotYetReceived) {
        snprintf(squawk_str, sizeof(squawk_str), "%04u", static_cast<unsigned>(aircraft.squawk % 10000));
    }

    // Build up NICNAC bitfield.
    uint16_t nicnac = 0;
    nicnac |= ((aircraft.surveillance_integrity_level & 0b11) << 14);            // SIL bitfield.
    nicnac |= ((aircraft.geometric_vertical_accuracy & 0b11) << 12);             // GVA bitfield
    nicnac |= ((aircraft.navigation_accuracy_category_position & 0b1111) << 8);  // NAC_p bitfield.
    nicnac |= ((aircraft.navigation_accuracy_category_velocity & 0b111) << 5);   // NAC_v bitfield.
    nicnac |= ((aircraft.navigation_integrity_category_baro & 0b1) << 4);        // NIC_baro bitfield.
    nicnac |= ((aircraft.navigation_integrity_category & 0b1111));               // NIC bitfield.

    // Build up ACDIMS bitfield.
    uint32_t acdims = (aircraft.system_design_assurance & 0b11);
    acdims |= (aircraft.width_m & 0b1111111) << 2;
    acdims |= (aircraft.length_m & 0b1111111) << 9;
    acdims |= (static_cast<int8_t>(aircraft.gnss_antenna_offset_right_of_reference_point_m) << 16);
    acdims |= (static_cast<int8_t>(aircraft.gnss_antenna_offset_forward_of_reference_point_m) << 24);

    char lat_str[kAWBDegStrMaxLen], lon_str[kAWBDegStrMaxLen];
    FormatAWBDeg(lat_str, sizeof(lat_str), aircraft.latitude_awb, 5);
    FormatAWBDeg(lon_str, sizeof(lon_str), aircraft.longitude_awb, 5);

    int16_t num_chars =  // Print everything except CRC into string buffer.
        snprintf(message_buf, kCSBeeMessageStrMaxLen - kCRCMaxNumChars - 1,
#if defined(ON_PICO) || defined(ON_HOST)
                 "#U:%06X,"  // ICAO, e.g. 3C65AC
                 "%X,"       // UAT_FLAGS, e.g. 123F35648
                 "%s,"       // CALL, e.g. N61ZP
                 "%s,"       // SQUAWK, e.g. 7232
                 "%d,"       // ECAT, e.g. 14
                 "%s,"       // LAT, e.g. 57.57634
                 "%s,"       // LON, e.g. 17.59554
                 "%d,"       // BARO_ALT, e.g. 5000
                 "%d,"       // GNSS_ALT, e.g. 5000
                 "%.0f,"     // DIR, e.g. 35
                 "%d,"       // SPEED, e.g. 464
                 "%d,"       // BARO_VRATE, e.g. -1344
                 "%d,"       // GNSS_VRATE, e.g. -1344
                 "%d,"       // UAT_EMERG
                 "%X,"       // NICNAC, e.g. 31BE89F2
                 "%X,"       // ACDIMS, e.g. 31BE89F2
                 "%d,"       // VERSION
                 "%d,"       // SIGS, e.g. -92
                 "%d,"       // SIGQ, e.g. 2
                 "%d,",      // UATFPS, e.g. 1
#else
                 // ESP32 and TI require 32-bit values to be formatted as "long" types.
                 "#U:%06lX,"  // ICAO, e.g. 3C65AC
                 "%lX,"       // UAT_FLAGS, e.g. 123F35648
                 "%s,"        // CALL, e.g. N61ZP
                 "%s,"        // SQUAWK, e.g. 7232
                 "%d,"        // ECAT, e.g. 14
                 "%s,"        // LAT, e.g. 57.57634
                 "%s,"        // LON, e.g. 17.59554
                 "%ld,"       // BARO_ALT, e.g. 5000
                 "%ld,"       // GNSS_ALT, e.g. 5000
                 "%.0f,"      // DIR, e.g. 35
                 "%ld,"       // SPEED, e.g. 464
                 "%ld,"       // BARO_VRATE, e.g. -1344
                 "%ld,"       // GNSS_VRATE, e.g. -1344
                 "%d,"        // UAT_EMERG
                 "%X,"        // NICNAC, e.g. 31BE89F2
                 "%lX,"       // ACDIMS, e.g. 31BE89F2
                 "%d,"        // VERSION
                 "%d,"        // SIGS, e.g. -92
                 "%d,"        // SIGQ, e.g. 2
                 "%d,",       // UATFPS, e.g. 1
#endif
                 aircraft.icao_address,                      // ICAO and address qualfiier
                 aircraft.flags,                             // FLAGS
                 aircraft.callsign,                          // CALL
                 squawk_str,                                 // SQUAWK
                 aircraft.emitter_category,                  // ECAT
                 lat_str,                                    // LAT
                 lon_str,                                    // LON
                 aircraft.baro_altitude_ft,                  // BARO_ALT
                 aircraft.gnss_altitude_ft,                  // GNSS_ALT
                 aircraft.direction_deg,                     // DIR
                 aircraft.speed_kts,                         // SPEED
                 aircraft.baro_vertical_rate_fpm,            // BARO_VRATE
                 aircraft.gnss_vertical_rate_fpm,            // GNSS_VRATE
                 aircraft.emergency_priority_status,         // UAT_EMERG
                 nicnac,                                     // NICNAC
                 acdims,                                     // ACDIMS
                 aircraft.uat_version,                       // VERSION
                 aircraft.last_message_signal_strength_dbm,  // SIGS
                 aircraft.last_message_signal_quality_bits,  // SIGQ
                 aircraft.metrics.valid_frames               // UATFPS
        );
    if (num_chars < 0) return num_chars;  // Check if snprintf call got busted.

    // Append a CRC.
    uint16_t crc = CalculateCRC16((uint8_t*)message_buf, num_chars);
    uint16_t crc_num_chars = snprintf(message_buf + num_chars, kCRCMaxNumChars + kEOLNumChars + 1, "%X\r\n",
                                      crc);  // Add CRC to the message buffer.

    return num_chars + crc_num_chars;
}

/**
 * Copies a text field for a CSBee sentence: commas and characters outside printable ASCII become '_'.
 * @param[out] dst Buffer of at least dst_len bytes; always NUL terminated.
 * @param[in] src Source string, read up to src_max_len characters or its NUL.
 */
inline void CopyCSBeeTextField(char dst[], size_t dst_len, const char* src, size_t src_max_len) {
    size_t i = 0;
    for (; i + 1 < dst_len && i < src_max_len && src[i] != '\0'; i++) {
        char c = src[i];
        dst[i] = (c < 0x20 || c > 0x7E || c == ',') ? '_' : c;
    }
    dst[i] = '\0';
}

/**
 * Appends the CRC and line ending to a CSBee sentence body.
 * @param[in,out] message_buf Buffer of kCSBeeMessageStrMaxLen bytes holding the body.
 * @param[in] num_chars Body length as returned by snprintf.
 * @retval Sentence length, negative on an encoding error, or kCSBeeMessageStrMaxLen if the body was truncated.
 */
inline int16_t AppendCSBeeCRC(char message_buf[], int num_chars) {
    if (num_chars < 0) return num_chars;
    if (num_chars >= kCSBeeMessageStrMaxLen - kCRCMaxNumChars - kEOLNumChars - 1) return kCSBeeMessageStrMaxLen;
    uint16_t crc = CalculateCRC16((uint8_t*)message_buf, num_chars);
    return num_chars + snprintf(message_buf + num_chars, kCRCMaxNumChars + kEOLNumChars + 1, "%X\r\n", crc);
}

/**
 * Writes an ADS-L sender as a CSBee #L sentence. String buffer must be of length kCSBeeMessageStrMaxLen.
 * @retval Number of characters written, negative on an encoding error, or kCSBeeMessageStrMaxLen if truncated.
 */
inline int16_t WriteCSBeeADSLAircraftMessageStr(char message_buf[], const ADSLAircraft& aircraft) {
    // #L:ADDR,ADDR_TYPE,FLAGS,TYPE,ECAT,LAT,LON,GNSS_ALT,DIR,SPEED,GNSS_VRATE,STATUS,EMERG,NICNAC,VERSION,SIGS,SIGQ,FPS,
    //    CRC\r\n
    // NICNAC as in #A and #U; ADS-L has no barometric integrity (NIC_baro 0).
    uint16_t nicnac = ((aircraft.source_integrity_level & 0b11) << 14) | ((aircraft.vertical_accuracy & 0b11) << 12) |
                      ((aircraft.GetNACp() & 0b1111) << 8) | ((aircraft.velocity_accuracy & 0b111) << 5) |
                      (aircraft.GetNIC() & 0b1111);

    char lat_str[kAWBDegStrMaxLen], lon_str[kAWBDegStrMaxLen];
    FormatAWBDeg(lat_str, sizeof(lat_str), aircraft.latitude_awb, 5);
    FormatAWBDeg(lon_str, sizeof(lon_str), aircraft.longitude_awb, 5);

    int num_chars = snprintf(message_buf, kCSBeeMessageStrMaxLen,
                             "#L:%06lX,%u,%lX,%u,%d,%s,%s,%ld,%.0f,%ld,%ld,%u,%u,%X,%u,%d,%d,%u,",
                             (unsigned long)(aircraft.address & 0xFFFFFF),  // ADDR
                             aircraft.address_mapping,                      // ADDR_TYPE
                             (unsigned long)aircraft.flags,                 // FLAGS
                             aircraft.category,                             // TYPE
                             aircraft.GetEmitterCategory(),                 // ECAT
                             lat_str, lon_str,                              // LAT, LON
                             (long)aircraft.gnss_altitude_ft,               // GNSS_ALT
                             aircraft.direction_deg,                        // DIR
                             (long)aircraft.speed_kts,                      // SPEED
                             (long)aircraft.gnss_vertical_rate_fpm,         // GNSS_VRATE
                             aircraft.flight_state,                         // STATUS
                             aircraft.emergency,                            // EMERG
                             nicnac,                                        // NICNAC
                             aircraft.protocol_version,                     // VERSION
                             aircraft.last_message_signal_strength_dbm,     // SIGS
                             aircraft.last_message_signal_quality_bits,     // SIGQ
                             aircraft.metrics.valid_frames);                // FPS
    return AppendCSBeeCRC(message_buf, num_chars);
}

/**
 * Writes a contact as the CSBee sentence of its source, #X. String buffer must be of length kCSBeeMessageStrMaxLen.
 * @retval Number of characters written, negative on an encoding error, or kCSBeeMessageStrMaxLen if truncated.
 */
inline int16_t WriteCSBeeContactAircraftMessageStr(char message_buf[], const ContactAircraft& aircraft) {
    // #X:ADDR,ADDR_TYPE,FLAGS,ECAT,LAT,LON,GNSS_ALT,DIR,SPEED,GNSS_VRATE,HACC,SIGS,SIGQ,FPS,CRC\r\n
    char lat_str[kAWBDegStrMaxLen], lon_str[kAWBDegStrMaxLen];
    FormatAWBDeg(lat_str, sizeof(lat_str), aircraft.latitude_awb, 5);
    FormatAWBDeg(lon_str, sizeof(lon_str), aircraft.longitude_awb, 5);

    int num_chars = snprintf(message_buf, kCSBeeMessageStrMaxLen,
                             "#%c:%06lX,%u,%lX,%d,%s,%s,%ld,%.0f,%ld,%ld,%u,%d,%d,%u,",
                             aircraft.SourceInfo().csbee_letter,
                             (unsigned long)(aircraft.address & 0xFFFFFF),  // ADDR
                             aircraft.address_type,                         // ADDR_TYPE
                             (unsigned long)aircraft.flags,                 // FLAGS
                             aircraft.emitter_category,                     // ECAT
                             lat_str, lon_str,                              // LAT, LON
                             (long)aircraft.gnss_altitude_ft,               // GNSS_ALT
                             aircraft.direction_deg,                        // DIR
                             (long)aircraft.speed_kts,                      // SPEED
                             (long)aircraft.gnss_vertical_rate_fpm,         // GNSS_VRATE
                             aircraft.horizontal_accuracy_m,                // HACC
                             aircraft.last_message_signal_strength_dbm,     // SIGS
                             aircraft.last_message_signal_quality_bits,     // SIGQ
                             aircraft.metrics.valid_frames);                // FPS
    return AppendCSBeeCRC(message_buf, num_chars);
}

/**
 * Writes a Remote ID drone as a CSBee #R sentence. String buffer must be of length kCSBeeMessageStrMaxLen.
 * @retval Number of characters written, negative on an encoding error, or kCSBeeMessageStrMaxLen if truncated.
 */
inline int16_t WriteCSBeeRemoteIDAircraftMessageStr(char message_buf[], const RemoteIDAircraft& aircraft) {
    // #R:ADDR,FLAGS,ID,ID_TYPE,TYPE,LAT,LON,GNSS_ALT,HEIGHT,HEIGHT_REF,DIR,SPEED,GNSS_VRATE,STATUS,OP_ID,OP_LAT,OP_LON,
    //    OP_ALT,SIGS,FPS,CRC\r\n
    char id_str[RemoteIDAircraft::kIDLenChars + 1], operator_id_str[RemoteIDAircraft::kIDLenChars + 1];
    CopyCSBeeTextField(id_str, sizeof(id_str), aircraft.uas_id, RemoteIDAircraft::kIDLenChars);
    CopyCSBeeTextField(operator_id_str, sizeof(operator_id_str), aircraft.operator_id, RemoteIDAircraft::kIDLenChars);

    char lat_str[kAWBDegStrMaxLen], lon_str[kAWBDegStrMaxLen];
    FormatAWBDeg(lat_str, sizeof(lat_str), aircraft.latitude_awb, 5);
    FormatAWBDeg(lon_str, sizeof(lon_str), aircraft.longitude_awb, 5);
    char op_lat_str[kAWBDegStrMaxLen], op_lon_str[kAWBDegStrMaxLen];
    FormatAWBDeg(op_lat_str, sizeof(op_lat_str), aircraft.operator_latitude_awb, 5);
    FormatAWBDeg(op_lon_str, sizeof(op_lon_str), aircraft.operator_longitude_awb, 5);

    int num_chars = snprintf(message_buf, kCSBeeMessageStrMaxLen,
                             "#R:%06lX,%lX,%s,%u,%u,%s,%s,%ld,%ld,%u,%.0f,%ld,%ld,%u,%s,%s,%s,%ld,%d,%u,",
                             (unsigned long)(aircraft.address & 0xFFFFFF),  // ADDR
                             (unsigned long)aircraft.flags,                 // FLAGS
                             id_str,                                        // ID
                             aircraft.uas_id_type,                          // ID_TYPE
                             aircraft.ua_type,                              // TYPE
                             lat_str, lon_str,                              // LAT, LON
                             (long)aircraft.gnss_altitude_ft,               // GNSS_ALT
                             (long)aircraft.height_above_takeoff_ft,        // HEIGHT
                             aircraft.height_type,                          // HEIGHT_REF
                             aircraft.direction_deg,                        // DIR
                             (long)aircraft.speed_kts,                      // SPEED
                             (long)aircraft.gnss_vertical_rate_fpm,         // GNSS_VRATE
                             aircraft.operational_status,                   // STATUS
                             operator_id_str,                               // OP_ID
                             op_lat_str, op_lon_str,                        // OP_LAT, OP_LON
                             (long)aircraft.operator_altitude_geo_ft,       // OP_ALT
                             aircraft.last_message_signal_strength_dbm,     // SIGS
                             aircraft.metrics.valid_frames);                // FPS
    return AppendCSBeeCRC(message_buf, num_chars);
}

inline int16_t WriteCSBeeStatisticsMessageStr(char message_buf[], uint16_t sdps, uint16_t raw_sfps, uint16_t sfps,
                                              uint16_t raw_esfps, uint16_t esfps, uint16_t raw_uatfps, uint16_t uatfps,
                                              uint16_t num_aircraft, uint32_t tscal, uint32_t uptime) {
    int16_t num_chars =  // Print everything except for CRC into string buffer.
        snprintf(message_buf, kCSBeeMessageStrMaxLen - kCRCMaxNumChars - 1,
#if defined(ON_PICO) || defined(ON_HOST)
                 "#S:%d,"  // CSBee Protocol Version
                 "%d,"     // SDPS, e.g. 106
                 "%d,"     // RAW_SFPS e.g. 30
                 "%d,"     // SFPS, e.g. 20
                 "%d,"     // RAW_ESFPS e.g. 15
                 "%d,"     // ESFPS, e.g. 13
                 "%d,"     // RAW_UATFPS, e.g. 5
                 "%d,"     // UATFPS, e.g. 4
                 "%d,"     // NUM_AIRCRAFT, e.g. 13
                 "%d,"     // TSCAL, e.g. 13999415
                 "%d,",    // UPTIME, e.g. 134
#else
                 // ESP32 and TI require 32-bit values to be formatted as "long" types.
                 "#S:%d,"  // CSBee Protocol Version
                 "%d,"     // SDPS, e.g. 106
                 "%d,"     // RAW_SFPS e.g. 30
                 "%d,"     // SFPS, e.g. 20
                 "%d,"     // RAW_ESFPS e.g. 15
                 "%d,"     // ESFPS, e.g. 13
                 "%d,"     // RAW_UATFPS, e.g. 5
                 "%d,"     // UATFPS, e.g. 4
                 "%d,"     // NUM_AIRCRAFT, e.g. 13
                 "%ld,"    // TSCAL, e.g. 13999415
                 "%ld,",   // UPTIME, e.g. 134
#endif
                 kCSBeeProtocolVersion, sdps, raw_sfps, sfps, raw_esfps, esfps, raw_uatfps, uatfps, num_aircraft, tscal,
                 uptime);
    if (num_chars < 0) return num_chars;  // Check if snprintf call got busted.

    // Append a CRC.
    uint16_t crc = CalculateCRC16((uint8_t*)message_buf, num_chars);
    uint16_t crc_num_chars = snprintf(message_buf + num_chars, kCRCMaxNumChars + kEOLNumChars + 1, "%X\r\n",
                                      crc);  // Add CRC to the message buffer.

    return num_chars + crc_num_chars;
}