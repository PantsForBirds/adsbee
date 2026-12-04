#pragma once

#include "aircraft_dictionary.hh"
#include "macros.hh"    // for MIN macro.
#include "settings.hh"  // for SettingsManager::RxPosition.

#include <math.h>  // NAN (unavailable AHRS fields).

// GDL90 is implemented based on this spec:
// https://www.faa.gov/sites/faa.gov/files/air_traffic/technology/adsb/archival/GDL90_Public_ICD_RevA.PDF

class GDL90Reporter {
   public:
    // Largest payload is 432 Byte UAT uplink message, this is an arbitrary expansion to account for added escape chars.
    static constexpr uint16_t kGDL90MessageMaxLenBytes = 600;
    static constexpr uint8_t kGDL90FlagByte = 0x7E;
    static constexpr uint8_t kGDL90ControlEscapeChar = 0x7D;

    static const uint16_t kGDL90CRC16Table[256];

    // Per the GDL90 data interface specification, the MSb of GDL90MessageType is always 0, so the value can range from
    // 0-127.
    enum GDL90MessageID : uint8_t {
        kGDL90MessageIDHeartbeat = 0,
        kGDL90MessageIDInitialization = 2,
        kGDL90MessageIDUplinkData = 7,
        kGDL90MessageIDHeightAboveTerrain = 9,
        kGDL90MessageIDOwnshipReport = 10,
        kGDL90MessageIDOwnshipGeometricAltitude = 11,
        kGDL90MessageIDTrafficReport = 20,
        kGDL90MessageIDBasicReport = 30,
        kGDL90MessageIDLongReport = 31,
        kGDL90MessageIDStratuxAHRS = 0x4C,  // Non-standard Stratux/iLevil AHRS report (consumed by AvareX, etc.).
        kGDL90MessageIDForeFlight = 0x65    // ForeFlight extension messages, disambiguated by a sub-ID byte.
    };

    // Sub-IDs for the ForeFlight extension message (kGDL90MessageIDForeFlight).
    enum GDL90ForeFlightSubID : uint8_t {
        kGDL90ForeFlightSubIDID = 0x00,    // Device ID / capabilities message.
        kGDL90ForeFlightSubIDAHRS = 0x01,  // Attitude / heading / airspeed message.
    };

    struct GDL90TargetReportData {
        enum AddressType : uint8_t {
            kAddressTypeADSBWithICAOAddress = 0,
            kAddressTypeADSBWithSelfAssignedAddress = 1,
            kAddressTypeTISBWithICAOAddress = 2,
            kAddressTypeTISBWithTrackFileID = 3,
            kAddressTypeSurfaceVehicle = 4,
            kAddressTypeGroundStationBeacon = 5
            // IDs 6-15 reserved.
        };

        // Indicate what type of data is contained in the 'tt' field in the ownship and traffic report messages.
        enum MiscIndicatorTrackOrHeadingValue : uint8_t {
            kMiscIndicatorTTNotValid = 0,
            kMiscIndicatorTTIsTrueTrackAngle = 0b1,
            kMiscIndicatorTTIsMagneticHeading = 0b10,
            kMiscIndicatorTTIsTrueHeading = 0b11
        };
        // Bit 2 (report extrapolated) stays 0: every report carries received data, never an extrapolated position.
        void SetMiscIndicator(MiscIndicatorTrackOrHeadingValue tt_value, bool aircraft_is_airborne) {
            misc_indicators = (aircraft_is_airborne << 3) | (tt_value & 0b11);
        }

        enum EmergencyPriorityCode : uint8_t {
            kEmergencyPriorityCodeNoEmergency = 0,
            kEmergencyPriorityCodeGeneralEmergency = 1,
            kEmergencyPriorityCodeMedicalEmergency = 2,
            kEmergencyPriorityCodeMinimumFuel = 3,
            kEmergencyPriorityCodeNoCommunication = 4,
            kEmergencyPriorityCodeUnlawfulInterference = 5,
            kEmergencyPriorityCodeDownedAircraft = 6
            // Codes 7-15 reserved.
        };

        // Sentinel for vertical rate field: encodes as 0x800 (not available) per GDL90 spec.
        static constexpr int kVerticalRateUnavailableFpm = INT32_MIN;

        // Note: Target with no valid position has lat, lon, and NIC set to 0.
        bool traffic_alert_status = false;  // 1 = Traffic Alert is active for this target.
        AddressType address_type =
            kAddressTypeADSBWithICAOAddress;  // Type of address conveyed in Participant Address field.
        uint32_t participant_address = 0;     // 24 bit ICAO address.
        uint32_t latitude_awb = 0;            // AWB, see geo_utils.hh.
        uint32_t longitude_awb = 0;
        int32_t altitude_ft = INT32_MIN;            // Encodes as 0xFFF (invalid) when out of [-1000, 101350] ft range.
        uint8_t misc_indicators = 0;                // Default: TT not valid, report updated, on the ground.
        uint8_t navigation_integrity_category = 0;  // Navigation Integrity Category (NIC).
        uint8_t navigation_accuracy_category_position = 0;  // Navigation Accuracy Category for Position (NACp).
        float speed_kts = -1.0f;  // Negative sentinel: encodes as 0xFFF (unavailable) per GDL90 spec.
        int vertical_rate_fpm = kVerticalRateUnavailableFpm;
        float direction_deg = 0.0f;
        uint8_t emitter_category = 0;
        char callsign[9] = "        ";  // 0-9, A-Z and space; sent space padded, other characters as spaces.
        EmergencyPriorityCode emergency_priority_code = kEmergencyPriorityCodeNoEmergency;  // 4 bits.
    };

    // Payload of the Ownship Geometric Altitude message (ID 11).
    struct GDL90OwnshipGeometricAltitudeData {
        // Vertical Figure of Merit sentinels, in meters.
        static constexpr uint16_t kVFOMNotAvailable = 0x7FFF;
        static constexpr uint16_t kVFOMMaxMeters = 0x7FFE;  // Means "more than 32766 m".

        int32_t geo_altitude_ft = 0;  // Geometric altitude, feet. Sent in 5 ft steps, clamped to the 16-bit field.
        bool vertical_warning = false;
        uint16_t vfom_m = kVFOMNotAvailable;
    };

    /**
     * Calculates the CRC for a buffer that contains a message ID and message data, then adds escapes, frames it with
     * flag bytes, and writes it to an output buffer.
     * @param[out] to_buf Output buffer to write to.
     * @param[in] to_buf_num_bytes Size of the output buffer, in bytes.
     * @param[in] unescaped_message Byte buffer that includes the message ID and message data, with no escapes added and
     * no framing bytes.
     * @param[in] unescaped_message_len_bytes Length of unescaped_message buffer, in bytes.
     * @retval Number of Bytes written to to_buf.
     */
    uint16_t WriteGDL90Message(uint8_t* to_buf, uint16_t to_buf_num_bytes, uint8_t* unescaped_message,
                               uint8_t unescaped_message_len_bytes);

    /**
     * Write a payload to a buffer, automatically adding escape sequences as required. Everything except for start and
     * end of message flags should be passed in as part of the payload.
     * @param[out] to_buf Buffer to write to.
     * @param[in] to_buf_num_bytes Number of bytes available in to_buf.
     * @param[in] from_buf Buffer to read from.
     * @param[in] from_buf_len_bytes Number of bytes to read in.
     * @retval Number of bytes written to to_buf.
     */
    uint16_t WriteBufferWithGDL90Escapes(uint8_t* to_buf, uint16_t to_buf_num_bytes, const uint8_t* from_buf,
                                         uint16_t from_buf_num_bytes);

    /**
     * Write a GDL90 Heartbeat message.
     * @param[out] to_buf Buffer to write to.
     * @param[in] to_buf_num_bytes Size of the output buffer, in bytes.
     * @param[in] timestamp_sec_since_0000z Timestamp in seconds since 0000Z (UTC) when utc_timing_is_valid, else
     * seconds since boot. Sent modulo one day.
     * @param[in] adsb_message_counts Number of ADS-B messages received in the previous second, including UAT and Mode
     * S. Clamped to the 10-bit field maximum of 1023. Packed into bits 1..0 of byte 6 (MS) and all of byte 7 (LS).
     * @param[in] uat_uplink_message_counts Number of UAT Uplink messages received in the previous second. Clamped to
     * the 5-bit field maximum of 31. Packed into bits 7..3 of byte 6.
     * @retval Number of Bytes written to to_buf.
     */
    uint16_t WriteGDL90HeartbeatMessage(uint8_t* to_buf, uint16_t to_buf_num_bytes, uint32_t timestamp_sec_since_0000z,
                                        uint16_t adsb_message_counts, uint16_t uat_uplink_message_counts);

    /**
     * Write a GDL90 Initialization message.
     * @param[out] to_buf Buffer to write to.
     * @param[in] to_buf_num_bytes Size of the output buffer, in bytes.
     * @retval Number of Bytes written to to_buf.
     */
    uint16_t WriteGDL90InitMessage(uint8_t* to_buf, uint16_t to_buf_num_bytes);
    /**
     * Write a GDL90 message for an uplink message received from UAT ground broadcast transceivers.
     * @param[out] to_buf Buffer to write to.
     * @param[in] to_buf_num_bytes Size of the output buffer, in bytes.
     * @param[in] uplink_payload Pointer to the uplink message payload data.
     * @param[in] uplink_payload_len_bytes Length of the uplink message payload, in bytes.
     * @param[in] tor_80ns_ticks Time Of Reception of the uplink data message, in 80ns ticks since the reference
     * timestamp in the Heartbeat message. Should never be larger than 1 second. Default value of 0xFFFFFF indicates
     * insufficient timing accuracy to provide a valid TOR.
     * @retval Number of Bytes written to to_buf.
     */
    uint16_t WriteGDL90UplinkDataMessage(uint8_t* to_buf, uint16_t to_buf_num_bytes, const uint8_t* uplink_payload,
                                         uint16_t uplink_payload_len_bytes, uint32_t tor_80ns_ticks = 0xFFFFFF);
    /**
     * Convert from MLAT 48MHz 64-bit counts to 24-bit UAT TOR ticks with resolution of 80ns.
     * @param[in] mlat_48mhz_64bit_counts 48MHz 64-bit counts.
     * @retval 24-bit UAT TOR ticks.
     */
    static inline uint32_t MLAT48MHz64BitCountsToUATTORTicks(uint64_t mlat_48mhz_64bit_counts) {
        // One 80 ns TOR tick is 3.84 counts at 48 MHz (x 25 / 96). The 24-bit result repeats every 96 << 24 counts, so
        // reduce by that first to keep the multiply from overflowing.
        return static_cast<uint32_t>((mlat_48mhz_64bit_counts % (96ull << 24)) * 25 / 96) & 0xFFFFFF;
    }

    /**
     * Write a GDL90 message for ownship or traffic data.
     * @param[out] to_buf Buffer to write to.
     * @param[in] to_buf_num_bytes Size of the output buffer, in bytes.
     * @param[in] data GDL90TargetReportData struct to use when populating the target report message.
     * @param[in] ownship Set to true if this message is an ownship report, false if it's a traffic report.
     */
    uint16_t WriteGDL90TargetReportMessage(uint8_t* to_buf, uint16_t to_buf_num_bytes,
                                           const GDL90TargetReportData& data, bool ownship = false);

    // Ground speed above which the ownship is flagged as airborne in the ownship report's misc indicators.
    static constexpr int32_t kOwnshipAirborneSpeedKts = 30;

    /**
     * Whether a receiver position source describes THIS device's own movement and may be reported as GDL90 ownship.
     * Only GNSS and a tracked aircraft with a matching ICAO address qualify. A fixed coordinate or the lowest tracked
     * aircraft is a receiver location for CPR decoding, not an ownship position.
     * @param[in] source Receiver position source.
     * @retval True if the source may populate the ownship report.
     */
    static bool IsValidOwnshipSource(SettingsManager::RxPosition::PositionSource source);

    /**
     * Populate an ownship report from the receiver position. This is the single builder for every GDL90 emitter (feed
     * sinks and the WiFi AP broadcast) so they cannot disagree about what counts as ownship.
     *
     * When no usable position exists, data is left as the GDL90 "no position" report (callsign and address type only,
     * lat/lon/NIC zero) rather than sending 0,0 as a real fix.
     * @param[out] data Target report data to fill. Callsign and address type are always written.
     * @param[in] rx_position Receiver position to report.
     * @param[in] rx_position_available Whether rx_position currently holds a fresh position.
     * @retval True if data carries a valid ownship position (also the value for the heartbeat's GPS Position Valid
     * flag), false otherwise.
     */
    static bool BuildOwnshipReportData(GDL90TargetReportData& data, const SettingsManager::RxPosition& rx_position,
                                       bool rx_position_available);

    /**
     * Write a GDL90 Ownship Geometric Altitude message (ID 11).
     * @param[out] to_buf Buffer to write to.
     * @param[in] to_buf_num_bytes Size of the output buffer, in bytes.
     * @param[in] data Geometric altitude and vertical metrics to send.
     * @retval Number of Bytes written to to_buf.
     */
    uint16_t WriteGDL90OwnshipGeometricAltitudeMessage(uint8_t* to_buf, uint16_t to_buf_num_bytes,
                                                       const GDL90OwnshipGeometricAltitudeData& data);

    /**
     * Convert a receiver's 1 sigma altitude error to a VFOM, which is a 95% bound (1.96 sigma for a normal error),
     * rounded up to whole meters. Integer math only.
     * @param[in] std_dev_cm Standard deviation of the altitude error, in centimeters.
     * @retval VFOM in meters, kVFOMMaxMeters if it does not fit, kVFOMNotAvailable for a negative input.
     */
    static uint16_t VFOMFromAltitudeStdDevCm(int32_t std_dev_cm);

    /**
     * A GNSS receiver's height above the WGS-84 ellipsoid (HAE) from its altitude above MSL and its geoid separation
     * (GGA field 11): HAE = MSL + geoid separation. Integer math only. Shared by the GDL90 Ownship Geometric Altitude
     * message and the FLARM NMEA ownship, so both send the same altitude.
     * @param[in] msl_altitude_ft GNSS altitude above MSL, feet.
     * @param[in] geoid_separation_valid Whether the receiver reported a geoid separation.
     * @param[in] geoid_separation_cm Geoid height above the WGS-84 ellipsoid, in centimeters.
     * @param[out] hae_ft Height above the ellipsoid, feet.
     * @retval False without a geoid separation, or with one outside the real +/-110 m (a bad sentence).
     */
    static bool GNSSHeightAboveEllipsoidFt(int32_t msl_altitude_ft, bool geoid_separation_valid,
                                           int32_t geoid_separation_cm, int32_t& hae_ft);

    /**
     * Populate an Ownship Geometric Altitude message from a GNSS receiver position. Only a GNSS ownship gets one: the
     * tracked aircraft source already reports that aircraft's pressure altitude in the ownship report.
     *
     * The ICD defines the field as height above the WGS-84 ellipsoid (HAE), and EFBs read it that way unless a
     * ForeFlight ID message says otherwise (we send none). GNSS receivers report altitude above MSL plus the geoid
     * separation (GGA), so HAE = MSL + geoid separation. Without a geoid separation no message is sent: an MSL value
     * read as HAE would be off by the geoid height (about 30 m in the US). The vertical warning bit is left clear,
     * as Stratux does: NMEA gives no fault detection status.
     * @param[out] data Message data to fill.
     * @param[in] rx_position Receiver position. gnss_altitude_ft is the GNSS altitude above MSL.
     * @param[in] rx_position_available Whether rx_position currently holds a fresh position.
     * @param[in] geoid_separation_valid Whether the receiver reported a geoid separation.
     * @param[in] geoid_separation_cm Geoid height above the WGS-84 ellipsoid, in centimeters.
     * @param[in] vfom_m Vertical Figure of Merit in meters, or kVFOMNotAvailable.
     * @retval True if a message should be sent: GNSS ownship with a fresh fix and a geoid separation.
     */
    static bool BuildOwnshipGeometricAltitudeData(GDL90OwnshipGeometricAltitudeData& data,
                                                  const SettingsManager::RxPosition& rx_position,
                                                  bool rx_position_available, bool geoid_separation_valid,
                                                  int32_t geoid_separation_cm, uint16_t vfom_m);

    /**
     * Write a GDL90 message for ownship or traffic data. This function calls the version that takes a
     * GDL90TargetReportData object, and is provided for convenience when sending Aircraft from an AircraftDictionary.
     * @param[out] to_buf Buffer to write to.
     * @param[in] to_buf_num_bytes Size of the output buffer, in bytes.
     * @param[in] aircraft Reference to Aircraft object to report. Could be a ModeSAircraft or UATAircraft.
     * @param[in] ownship Set to true if this message is an ownship report, false if it's a traffic report.
     */
    uint16_t WriteGDL90TargetReportMessage(uint8_t* to_buf, uint16_t to_buf_num_bytes, const ModeSAircraft& aircraft,
                                           bool ownship = false);
    uint16_t WriteGDL90TargetReportMessage(uint8_t* to_buf, uint16_t to_buf_num_bytes, const UATAircraft& aircraft,
                                           bool ownship = false);
    // Broadcast Remote ID drone reported as a GDL90 traffic target (emitter category 14 = UAV, self-assigned address).
    uint16_t WriteGDL90TargetReportMessage(uint8_t* to_buf, uint16_t to_buf_num_bytes, const RemoteIDAircraft& aircraft,
                                           bool ownship = false);
    // ADS-L sender as a GDL90 traffic target: geometric altitude, ICAO address type only for ICAO (AMT 5) addresses.
    uint16_t WriteGDL90TargetReportMessage(uint8_t* to_buf, uint16_t to_buf_num_bytes, const ADSLAircraft& aircraft,
                                           bool ownship = false);

    // Sentinels for the ForeFlight AHRS message.
    static constexpr uint16_t kAHRSAngleInvalid = 0x7FFF;     // Roll / pitch invalid.
    static constexpr uint16_t kAHRSHeadingInvalid = 0xFFFF;   // Heading invalid.
    static constexpr uint16_t kAHRSAirspeedInvalid = 0xFFFF;  // IAS / TAS invalid.

    /**
     * Write a ForeFlight AHRS message (message ID 0x65, sub-ID 0x01). Reports attitude, heading, and airspeed for
     * the ownship's synthetic attitude indicator. Per the ForeFlight spec all multi-byte fields are big-endian.
     * @param[out] to_buf Buffer to write to.
     * @param[in] to_buf_num_bytes Size of the output buffer, in bytes.
     * @param[in] roll_deg Roll angle in degrees, + = right side down. Clamped to [-180, 180].
     * @param[in] pitch_deg Pitch angle in degrees, + = nose up. Clamped to [-180, 180].
     * @param[in] heading_deg Heading in degrees, 0..360. Clamped to [-360, 360]. NAN = invalid (0xFFFF). The spec
     * requires a heading, not a track.
     * @param[in] heading_is_magnetic true = magnetic heading (sets bit 15), false = true heading.
     * @param[in] angle_valid If false, roll / pitch / heading are emitted as their invalid sentinels.
     * @param[in] ias_kts Indicated airspeed in knots, or negative to emit the invalid sentinel.
     * @param[in] tas_kts True airspeed in knots, or negative to emit the invalid sentinel.
     * @retval Number of Bytes written to to_buf.
     */
    uint16_t WriteGDL90ForeFlightAHRSMessage(uint8_t* to_buf, uint16_t to_buf_num_bytes, float roll_deg,
                                             float pitch_deg, float heading_deg, bool heading_is_magnetic,
                                             bool angle_valid, int32_t ias_kts = -1, int32_t tas_kts = -1);

    /**
     * Write a Stratux / iLevil AHRS message (non-standard message ID 0x4C, marker 0x45, sub-ID 0x01). This is the
     * AHRS dialect consumed by AvareX and other Stratux-compatible EFBs. Roll, pitch, heading, and optionally
     * slip/skid, turn rate and G-load are populated (as Stratux does, main/gps.go makeAHRSGDL90Report); airspeed,
     * pressure altitude and vertical speed are emitted as their invalid sentinels. All multi-byte fields are
     * big-endian signed, in tenths.
     * @param[out] to_buf Buffer to write to.
     * @param[in] to_buf_num_bytes Size of the output buffer, in bytes.
     * @param[in] roll_deg Roll angle in degrees, + = right side down.
     * @param[in] pitch_deg Pitch angle in degrees, + = nose up.
     * @param[in] heading_deg Heading in degrees. NAN = invalid (0x7FFF).
     * @param[in] angle_valid If false, roll / pitch / heading / slip / turn rate / G are emitted as the invalid
     * sentinel (0x7FFF).
     * @param[in] slip_skid_deg Slip/skid field in degrees, as Stratux sends it (-AHRSSlipSkid). NAN = invalid.
     * @param[in] turn_rate_dps Rate of turn in degrees per second, + = right. NAN = invalid.
     * @param[in] g_load Load factor in G (1.0 in level flight). NAN = invalid.
     * @retval Number of Bytes written to to_buf.
     */
    uint16_t WriteGDL90StratuxAHRSMessage(uint8_t* to_buf, uint16_t to_buf_num_bytes, float roll_deg, float pitch_deg,
                                          float heading_deg, bool angle_valid, float slip_skid_deg = NAN,
                                          float turn_rate_dps = NAN, float g_load = NAN);

    /**
     * Write a ForeFlight ID message (message ID 0x65, sub-ID 0x00). Identifies the device and advertises
     * capabilities. ForeFlight recommends sending this roughly once per second. All multi-byte fields are big-endian.
     * @param[out] to_buf Buffer to write to.
     * @param[in] to_buf_num_bytes Size of the output buffer, in bytes.
     * @param[in] device_serial 64-bit device serial number. 0xFFFFFFFFFFFFFFFF indicates invalid / unknown.
     * @param[in] device_name Short device name, packed into an 8-byte space-padded field (truncated if longer).
     * @param[in] device_long_name Long device name, packed into a 16-byte space-padded field (truncated if longer).
     * @param[in] wgs84_geo_alt_datum true = geometric altitude datum is WGS-84 ellipsoid (capabilities bit 0 = 0),
     * false = MSL / geoid (capabilities bit 0 = 1). Must match the datum of the Ownship Geometric Altitude message, which
     * is WGS-84 here (BuildOwnshipGeometricAltitudeData).
     * @retval Number of Bytes written to to_buf.
     */
    uint16_t WriteGDL90ForeFlightIDMessage(uint8_t* to_buf, uint16_t to_buf_num_bytes,
                                           uint64_t device_serial = 0xFFFFFFFFFFFFFFFFULL,
                                           const char* device_name = "ADSBee",
                                           const char* device_long_name = "ADSBee",
                                           bool wgs84_geo_alt_datum = true);

    // Bit Flags for Message ID 0 (Heartbeat).
    bool uat_initialized = true;
    bool gnss_position_valid = false;
    bool maintenance_required = false;
    bool utc_timing_is_valid = false;
    bool csa_requested = false;
    bool csa_not_available = false;

    // Bit Flags for Message ID 2 (Initialization).
    bool audio_test = false;
    bool audio_inhibit = false;
    bool cdti_ok = false;
    bool csa_audio_disable = false;
    bool csa_disable = false;

    /**
     * Calculate a 16-bit CRC using the pre-calculated GDL90 CRC table.
     * @param[in] buf Pointer to the message payload.
     * @param[in] buf_len_bytes Payload length in bytes.
     * @param[in] initial_crc Initial CRC value, default is 0. This can be used to calculate the CRC of a message in
     * parts.
     * @retval Calculated 16-bit CRC value.
     */
    inline uint16_t CalculateGDL90CRC16(const uint8_t* buf, uint16_t buf_len_bytes, uint16_t initial_crc = 0) {
        uint32_t i;
        uint16_t crc = initial_crc;
        for (i = 0; i < buf_len_bytes; i++) {
            crc = kGDL90CRC16Table[crc >> 8] ^ (crc << 8) ^ buf[i];
        }
        return crc;
    }
};