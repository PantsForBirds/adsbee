#pragma once

#include <cstdint>

#include "adsb_types.hh"
#include "buffer_utils.hh"

static constexpr uint16_t kUATSyncNumBits = 36;
static constexpr uint16_t kUATSyncNumBytes = CeilBitsToBytes(kUATSyncNumBits);

/**
 * A raw sub-GHz packet: a UAT ADS-B packet, an ADS-L packet (RawADSLPacket) or a decoded contact (SubGHzContact),
 * tagged by protocol. The radio runs one protocol at a time, and all share every queue and CompositeArray section. UAT
 * ground uplinks have their own type (RawUATUplinkPacket).
 */
class RawSubGHzPacket {
   public:
    enum Protocol : uint8_t { kProtocolUATADSB = 0, kProtocolADSL = 1, kProtocolContact = 2 };

    static const uint64_t kUATSyncWord = 0b1110'10101100'11011101'10100100'11100010;  // 0xEACDDA4E2

    // Split the 36-bit sync word into 32 most-significant bits (used as the Sync word by the MCU), and 4
    // least-significant bits that get ingested as the first Byte of the message, used to discriminate between uplink
    // and ADS-B packets.
    static const uint32_t kUATSyncWordMS32 = (kUATSyncWord >> 4) & 0xFFFFFFFF;
    static const uint8_t kUATSyncWordLS4 = kUATSyncWord & 0xF;

    /**
     * UAT downlink message parameters.
     */
    static constexpr uint16_t kUATShortADSBMessagePayloadNumBits = 144;
    static constexpr uint16_t kUATShortADSBMessagePayloadNumBytes = CeilBitsToBytes(kUATShortADSBMessagePayloadNumBits);
    static constexpr uint16_t kUATShortADSBMessageFECParityNumBits = 96;
    static constexpr uint16_t kUATShortADSBMessageFECParityNumBytes =
        CeilBitsToBytes(kUATShortADSBMessageFECParityNumBits);
    static constexpr uint16_t kUATShortADSBMessageNumBits =
        kUATShortADSBMessagePayloadNumBits + kUATShortADSBMessageFECParityNumBits;
    static constexpr uint16_t kUATShortADSBMessageNumBytes = CeilBitsToBytes(kUATShortADSBMessageNumBits);

    static constexpr uint16_t kUATLongADSBMessagePayloadNumBits = 272;
    static constexpr uint16_t kUATLongADSBMessagePayloadNumBytes = CeilBitsToBytes(kUATLongADSBMessagePayloadNumBits);
    static constexpr uint16_t kUATLongADSBMessageFECParityNumBits = 112;
    static constexpr uint16_t kUATLongADSBMessageFECParityNumBytes =
        CeilBitsToBytes(kUATLongADSBMessageFECParityNumBits);
    static constexpr uint16_t kUATLongADSBMessageNumBits =
        kUATLongADSBMessagePayloadNumBits + kUATLongADSBMessageFECParityNumBits;
    static constexpr uint16_t kUATLongADSBMessageNumBytes = CeilBitsToBytes(kUATLongADSBMessageNumBits);

    // Buffer size of every sub-GHz packet: the longest UAT ADS-B message. ADS-L packets are shorter.
    static constexpr uint16_t kMaxPacketNumBytes =
        kUATLongADSBMessagePayloadNumBytes + kUATLongADSBMessageFECParityNumBytes;

    RawSubGHzPacket(const char* rx_string, int16_t sigs_dbm_in = INT16_MIN, int16_t sigq_bits_in = INT16_MIN,
                    uint64_t mlat_48mhz_64bit_counts = 0);
    RawSubGHzPacket(uint8_t rx_buffer[kMaxPacketNumBytes], uint16_t rx_buffer_len_bytes,
                    int16_t sigs_dbm_in = INT16_MIN, int16_t sigq_bits_in = INT16_MIN,
                    uint64_t mlat_48mhz_64bit_counts = 0);

    /**
     * Default constructor.
     */
    RawSubGHzPacket() {}

    /**
     * Rescales the 48MHz timestamp to a 12MHz timestamp.
     * @retval 12MHz timestamp.
     */
    uint64_t GetMLAT12MHzCounter() const { return (mlat_48mhz_64bit_counts >> 2) & 0xFFFFFFFFFFFF; }

    /**
     * Helper function that returns the timestamp in seconds. Used to abstract the MLAT timestamp resolution for
     * functions that don't care about it.
     * @return Timestamp in seconds.
     */
    uint64_t GetTimestampMs() const { return mlat_48mhz_64bit_counts / 48000; }

    uint8_t buffer[kMaxPacketNumBytes] = {0};
    uint16_t buffer_len_bytes = 0;

    int16_t sigs_dbm = INT16_MIN;         // Signal strength, in dBm.
    int16_t sigq_bits = INT16_MIN;        // Signal quality (num bits corrected by FEC, 0 = best).
    uint8_t protocol = kProtocolUATADSB;  // Protocol enum.
    uint8_t channel = 0;                  // ADS-L channel (RawADSLPacket::Channel), else 0.
    // Receive time (sync word detection) in 48 MHz MLAT counts, on the Mode S time base, or 0 (none: the sub-GHz radio
    // isn't synced yet). The radio timer is converted with MLATTimeSync on the receiving chip (CC1312 at receive, m1421
    // at ingest).
    uint64_t mlat_48mhz_64bit_counts = 0;
};
// protocol and channel sit in what was alignment padding, so the size every queue and CompositeArray uses is unchanged.
static_assert(sizeof(RawSubGHzPacket) == 64, "RawSubGHzPacket must stay 64 bytes.");

/**
 * Picks how many bytes to receive after the first 32 sync word bits, while the packet is still arriving (sub-GHz radio
 * CMD_PROP_SET_LEN). The last 4 sync bits pick ADS-B (0x2) or ground uplink (0xD) by nearest match, so 1-bit errors
 * are tolerated; 2-bit ties go to ADS-B, the common and shorter case. The payload type code is not error-corrected yet:
 * type 0 (basic) reads 30 bytes, anything else 48.
 * @param[in] sync_word_ls4 4 least significant bits of the received sync word.
 * @param[in] payload_type_code Uncorrected 5-bit payload type code.
 * @retval Number of bytes to receive (30, 48 or 552).
 */
uint16_t UATMessageLenBytesFromSyncAndPayloadType(uint8_t sync_word_ls4, uint8_t payload_type_code);

class DecodedUATADSBPacket {
   public:
    static constexpr uint16_t kMaxPacketSizeBytes = RawSubGHzPacket::kMaxPacketNumBytes;
    static constexpr uint16_t kMaxPacketLenBits = 420;  // 420 bits = 52.5 bytes, round up to 53 bytes.
    static constexpr uint16_t kDebugStrLen = 200;

    // Some data blocks are at the same offset in UAT ADS-B messages when they are present, regardless of MDB type code.
    // These offsets are defined here for convenience. Note that some other message data block members have different
    // offsets depending on the MDB type code, so they are not defined here.
    static constexpr uint16_t kHeaderOffsetBytes = 0;
    static constexpr uint16_t kStateVectorOffsetBytes = 4;
    static constexpr uint16_t kModeStatusOffsetBytes = 17;
    static constexpr uint16_t kAuxiliaryStateVectorOffsetBytes = 29;

    static constexpr float kDegPerUATAWBTick = 360.0f / 16777216.0f;  // 360 degrees / 2^24, for lat/lon

    enum UATADSBMessageFormat : uint8_t {
        kUATADSBMessageFormatInvalid = 0,
        kUATADSBMessageFormatShort = 1,
        kUATADSBMessageFormatLong = 2
    };

    /**
     * Data Block Fields
     */
    static inline int32_t AltitudeEncodedToAltitudeFt(uint16_t altitude_encoded) {
        if (altitude_encoded == 0) {
            return INT32_MIN;  // Invalid altitude.
        }
        // Code 4095 means "> 101,337.5 ft" (UAT Tech Manual Table 2-14); reported as 101,350 ft, like dump978.
        return 25 * (altitude_encoded - 1) - 1000;  // Convert to feet.
    };

    /**
     * Decode North horizontal velocity in kts from the horizontal velocity field in the state vector. Helper function
     * used by HorizontalVelocityToTrackAndSpeedKts when the aircraft is not on the ground.
     * @param[in] horizontal_velocity Horizontal velocity in the state vector, in kts.
     * @param[in] air_ground_state Air-ground state from the UAT state vector.
     * @return North velocity in kts, or INT32_MIN if N/S velocity is not available.
     */
    static inline int32_t HorizontalVelocityToNorthVelocityKts(uint32_t horizontal_velocity,
                                                               ADSBTypes::AirGroundState air_ground_state) {
        uint32_t data = horizontal_velocity >> 11;
        uint32_t north_velocity = data & 0x3FF;  // Get the 10-bit north velocity.
        if (north_velocity <= 0) {
            return INT32_MIN;  // N/S velocity not available.
        }
        uint32_t multiplier = ADSBTypes::AirGroundStateIsSupersonic(air_ground_state) ? 4 : 1;
        // Sign bit 1 is north, 0 is south.
        return (north_velocity - 1) * ((data & (1 << 10)) == 0 ? 1 : -1) * multiplier;
    }

    /**
     * Decode East horizontal velocity in kts from the horizontal velocity field in the state vector. Helper function
     * used by HorizontalVelocityToTrackAndSpeedKts when the aircraft is not on the ground.
     * @param[in] horizontal_velocity Horizontal velocity in the state vector, in kts.
     * @param[in] air_ground_state Air-ground state from the UAT state vector.
     * @return East velocity in kts, or INT32_MIN if E/W velocity is not available.
     */
    static inline int32_t HorizontalVelocityToEastVelocityKts(uint32_t horizontal_velocity,
                                                              ADSBTypes::AirGroundState air_ground_state) {
        uint32_t data = horizontal_velocity & 0x7FF;  // Get the 11-bit east/west velocity.
        uint32_t east_velocity = data & 0x3FF;        // Get the 10-bit east velocity.
        if (east_velocity <= 0) {
            return INT32_MIN;  // E/W velocity not available.
        }
        uint32_t multiplier = ADSBTypes::AirGroundStateIsSupersonic(air_ground_state) ? 4 : 1;
        // Sign bit 1 is east, 0 is west.
        return (east_velocity - 1) * ((data & (1 << 10)) == 0 ? 1 : -1) * multiplier;
    }

    /**
     * Calculates the aircraft track from north/east velocity contained in the horizontal_velocity and air_ground_state
     * fields. If horizontal velocity info is not available, track is set to 0.0f, speed is set to INT32_MIN, and
     * returned direction is set to kDirectionTypeNotAvailable. Speed and direction are independently valid.
     * @param[in] horizontal_velocity Horizontal velocity in the state vector, in kts.
     * @param[in] air_ground_state Air-ground state from the UAT state vector.
     * @param[out] direction_deg_ref Output parameter for the calculated direction in degrees.
     * @param[out] speed_kts_ref Output parameter for the calculated speed in kts.
     * @retval DirectionType indicating the type of direction calculated.
     */
    static ADSBTypes::DirectionType HorizontalVelocityToDirectionDegAndSpeedKts(
        uint32_t horizontal_velocity, ADSBTypes::AirGroundState air_ground_state, float& direction_deg_ref,
        int32_t& speed_kts_ref);

    /**
     * Decodes the vertical velocity field from a UAT ADS-B packet. Uses an AirGroundState to determine whether the
     * field can be interpreted as a vertical velocity. Returns the vertical rate source used to measure the vertcial
     * velcoity if it was decoded successfully, or returns kVerticalRateSourceNotAvailable while setting the vertical
     * rate to INT32_MIN otherwise.
     * @param[in] vertical_velocity Encoded vertical velocity field.
     * @param[in] air_ground_state AirGroundState used to interpret the vertical velcoity field.
     * @param[out] vertical_rate_fpm_ref Reference that gets set to the decoded vertical rate.
     * @retval The source the vertical rate is from, or kVerticalRateSourceNotAvailable if decoding was unsuccessful.
     */
    static ADSBTypes::VerticalRateSource VerticalVelocityToVerticalRateFpm(uint32_t vertical_velocity,
                                                                           ADSBTypes::AirGroundState air_ground_state,
                                                                           int32_t& vertical_rate_fpm_ref);

    /**
     * Decodes the Aircraft/Vehicle (A/V) size field, sent instead of vertical rate on the ground (UAT Tech Manual
     * Tables 2-34 to 2-36).
     * @param[in] av_dimensions_encoded Encoded Aircraft/Vehicle field.
     * @param[out] width_m_ref Reference that gets set to the decoded width.
     * @param[out] length_m_ref Reference that gets set to the decoded length.
     * @retval kAVDimensionsTypeGNSSSensorOffset if the Position Offset Applied bit is set, else
     * kAVDimensionsTypeAVLengthWidth. Width and length are the A/V dimensions either way.
     */
    static ADSBTypes::AVDimensionsType DecodeAVDimensions(uint32_t av_dimensions_encoded, int16_t& width_m_ref,
                                                          int16_t& length_m_ref);

    struct __attribute__((packed)) UATHeader {
        uint8_t mdb_type_code     : 5;  // Message Data Block (MDB) type code.
        uint8_t address_qualifier : 3;
        uint32_t icao_address     : 24;  // ICAO address of the aircraft.
    };

    struct __attribute__((packed)) UATStateVector {
        uint32_t latitude_awb                      : 23;
        uint32_t longitude_awb                     : 24;
        bool altitude_is_geometric_altitude        : 1;
        uint16_t altitude_encoded                  : 12;
        uint8_t nic                                : 4;
        ADSBTypes::AirGroundState air_ground_state : 2;
        uint8_t reserved                           : 1;
        uint32_t horizontal_velocity               : 22;
        union {
            uint16_t vertical_velocity          : 11;
            uint16_t aircraft_length_width_code : 11;
        };
        // Byte 17 bits 5-8: UTC coupled flag (MSB) for ADS-B, 4-bit site ID for TIS-B (address qualifier 2 or 3).
        // Not a bool, which would collapse the site ID to 1.
        uint8_t utc_coupled_or_tis_b_site_id : 4;
    };

    struct __attribute__((packed)) UATModeStatus {
        uint16_t emitter_category_and_callsign_chars_1_2
            : 16;                                  // Emitter category and first two characters of callsign.
        uint16_t callsign_chars_3_4_5       : 16;  // Next three characters of callsign.
        uint16_t callsign_chars_6_7_8       : 16;  // Last three characters of callsign.
        uint8_t emergency_priority_status   : 3;   // Emergency / priority status.
        uint8_t uat_version                 : 3;   // UAT protocol version.
        uint8_t sil                         : 2;   // Source Integrity Level (SIL).
        uint8_t transmit_mso                : 6;
        uint8_t reserved1                   : 2;  // Reserved bits.
        uint8_t nac_p                       : 4;  // Navigation Accuracy Category Position (NACp).
        uint8_t nac_v                       : 3;  // Navigation Accuracy Category Velocity (NACv).
        uint8_t nic_baro                    : 1;  // Navigation Integrity Category Barometric Altitude (NICbaro).
        uint8_t capability_codes            : 2;  // Capability codes.
        uint8_t operational_modes           : 3;  // Operational modes.
        uint8_t heading_uses_magnetic_north : 1;  // True if heading uses magnetic north, false if true north.
        uint8_t csid      : 1;  // 1 if callsign can be interpreted as usual. 0 for alternate national use.
        uint8_t reserved2 : 8;
    };

    struct __attribute__((packed)) UATAuxiliaryStateVector {
        uint16_t secondary_altitude_encoded : 12;
        uint32_t reserved                   : 28;
    };

    struct __attribute__((packed)) UATTargetState {
        uint16_t target_heading_or_track_angle_info : 15;
        uint32_t target_altitude_info               : 17;
    };

    struct __attribute__((packed)) UATTrajectoryChange {
        uint32_t reserved;  // Currently set to all 0's by transponders for 2005 version of tech manual.
    };

    DecodedUATADSBPacket(const RawSubGHzPacket& packet_in);
    DecodedUATADSBPacket() : raw((char*)"") { debug_string[0] = '\0'; }
    DecodedUATADSBPacket(const char* rx_string, int32_t sigs_dbm = INT32_MIN, int32_t sigq_bits = INT32_MIN,
                         uint64_t mlat_48mhz_64bit_counts = 0);

    /**
     * Decoding functions for message data blocks.
     */
    static void DecodeHeader(uint8_t* data, UATHeader& header_ref);
    static void DecodeStateVector(uint8_t* data, UATStateVector& state_vector_ref);
    static void DecodeModeStatus(uint8_t* data, UATModeStatus& mode_status_ref);
    static void DecodeAuxiliaryStateVector(uint8_t* data, UATAuxiliaryStateVector& aux_state_vector_ref);
    static void DecodeTargetState(uint8_t* data, UATTargetState& target_state_ref);

    /**
     * Returns true if the packet is valid (FEC decoded successfully and packet has a recognized format).
     * @return True if the packet is valid, false otherwise.
     */
    inline bool IsValid() const { return is_valid; }

    /**
     * Function used for testing, when we want to populate the payload but not the FEC parity bytes.
     * @retval True if the valid was ingested successfully, false otherwise.
     */
    inline bool ReconstructWithoutFEC() {
        ConstructUATADSBPacket(false);  // Re-run packet digestion without FEC correction.
        return is_valid;
    }

    int GetBufferLenBytes() const { return raw.buffer_len_bytes; }
    RawSubGHzPacket GetRaw() const { return raw; }
    RawSubGHzPacket* GetRawPtr() { return &raw; }

    /**
     * Returns the ICAO address of the aircraft if the packet is valid and has a header, otherwise returns 0.
     */
    uint32_t GetICAOAddress() const;

    UATADSBMessageFormat message_format = kUATADSBMessageFormatInvalid;

    // Always has header.
    bool has_state_vector = false;            // True if the packet has a state vector.
    bool has_mode_status = false;             // True if the packet has a mode status.
    bool has_auxiliary_state_vector = false;  // True if the packet has an auxiliary
    bool has_target_state = false;            // True if the packet has a target state.
    bool has_trajectory_change = false;       // True if the packet has a trajectory change

    UATHeader header = {};                                // Pointer to the UAT header.
    UATStateVector state_vector = {};                     // Pointer to the UAT state vector.
    UATModeStatus mode_status = {};                       // Pointer to the UAT mode status.
    UATAuxiliaryStateVector auxiliary_state_vector = {};  // Pointer to the UAT auxiliary state vector.
    UATTargetState target_state = {};                     // Pointer to the UAT target state.
    UATTrajectoryChange trajectory_change = {};           // Pointer to the UAT trajectory change.

    char debug_string[kDebugStrLen] = "";

    bool is_valid = false;
    RawSubGHzPacket raw;

   private:
    /**
     * Helper function that consolidates constructor implementation for the various constructors.
     * @param[in] run_fec If true, runs Reed-Solomon FEC decoding on the received message. If false, does not run FEC.
     *                    Used for testing purposes when we want to populate the payload but not the FEC parity bytes.
     *                    Defaults to true (set run_fec to false to skip FEC decoding).
     */
    void ConstructUATADSBPacket(bool run_fec = true);
};

class RawUATUplinkPacket {
   public:
    static const uint64_t kSyncWord = 0b0001'01010011'00100010'01011011'00011101;  // 0x153225B1D

    // Split the 36-bit sync word into 32 most-significant bits (used as the Sync word by the MCU), and 4
    // least-significant bits that get ingested as the first Byte of the message, used to discriminate between uplink
    // and ADS-B packets.
    static const uint32_t kSyncWordMS32 = (kSyncWord >> 4) & 0xFFFFFFFF;
    static const uint8_t kSyncWordLS4 = kSyncWord & 0xF;

    static constexpr uint16_t kUplinkMessageNumBlocks = 6;
    static constexpr uint16_t kUplinkMessageBlockPayloadNumBytes = 72;
    static constexpr uint16_t kUplinkMessageBlockFECParityNumBytes = 20;
    static constexpr uint16_t kUplinkMessageBlockNumBytes =
        kUplinkMessageBlockPayloadNumBytes + kUplinkMessageBlockFECParityNumBytes;

    static constexpr uint16_t kUplinkMessagePayloadNumBytes =
        kUplinkMessageNumBlocks * kUplinkMessageBlockPayloadNumBytes;

    static constexpr uint16_t kUplinkMessageNumBytes =
        kUplinkMessageNumBlocks * kUplinkMessageBlockNumBytes;  // Maximum size of a UAT uplink message.

    struct __attribute__((packed)) UATUplinkDataBlock {
        uint32_t ground_station_latitude_awb  : 23;  // Ground station latitude in AWB format.
        uint32_t ground_station_longitude_awb : 24;  // Ground station longitude in AWB format.
        bool pos_valid                        : 1;   // Position validity flag.
        bool utc_coupled                      : 1;
        bool reserved1                        : 1;
        bool app_data_valid                   : 1;
        uint8_t slot_id                       : 5;
        uint8_t tis_b_site_id                 : 4;
        uint8_t reserved2                     : 4;
        // Subsequent Bytes are application data.
    };

    RawUATUplinkPacket(const char* rx_string, int16_t sigs_dbm_in = INT16_MIN, int16_t sigq_bits_in = INT16_MIN,
                       uint64_t mlat_48mhz_64bit_counts = 0);
    RawUATUplinkPacket(uint8_t rx_buffer[kUplinkMessageNumBytes], uint16_t rx_buffer_len_bytes,
                       int16_t sigs_dbm_in = INT16_MIN, int16_t sigq_bits_in = INT16_MIN,
                       uint64_t mlat_48mhz_64bit_counts = 0);

    /**
     * Default constructor.
     */
    RawUATUplinkPacket() {}

    /**
     * Rescales the 48MHz timestamp to a 12MHz timestamp.
     * @retval 12MHz timestamp.
     */
    uint64_t GetMLAT12MHzCounter() const { return (mlat_48mhz_64bit_counts >> 2) & 0xFFFFFFFFFFFF; }

    /**
     * Helper function that returns the timestamp in seconds. Used to abstract the MLAT timestamp resolution for
     * functions that don't care about it.
     * @return Timestamp in seconds.
     */
    uint64_t GetTimestampMs() const { return mlat_48mhz_64bit_counts / 48000; }

    uint8_t encoded_message[kUplinkMessageNumBytes] = {0};
    uint16_t encoded_message_len_bytes = 0;

    int16_t sigs_dbm = INT16_MIN;   // Signal strength, in dBm.
    int16_t sigq_bits = INT16_MIN;  // Signal quality (num bits corrected by FEC, 0 = best).
    // Receive time (sync word detection) in 48 MHz MLAT counts, on the Mode S time base, or 0 (none: the sub-GHz radio
    // isn't synced yet). The radio timer is converted with MLATTimeSync on the receiving chip (CC1312 at receive, m1421
    // at ingest).
    uint64_t mlat_48mhz_64bit_counts = 0;
};

class DecodedUATUplinkPacket {
   public:
    static constexpr uint16_t kDebugStrLen = 200;
    static constexpr uint16_t kDecodedPayloadNumBytes =
        432;  // Bytes of a fully decoded payload after FEC is applied and parity blocks are removed.

    DecodedUATUplinkPacket(const RawUATUplinkPacket& packet_in);
    DecodedUATUplinkPacket() : raw((char*)"") {}
    DecodedUATUplinkPacket(const char* rx_string, int32_t sigs_dbm = INT32_MIN, int32_t sigq_bits = INT32_MIN,
                           uint64_t mlat_48mhz_64bit_counts = 0);

    /**
     * Helper function that consolidates constructor implementation for the various constructors.
     * @param[in] run_fec If true, runs Reed-Solomon FEC decoding on the received message. If false, does not run FEC.
     *                    Used for testing purposes when we want to populate the payload but not the FEC parity bytes.
     *                    Defaults to true (set run_fec to false to skip FEC decoding).
     */
    void ConstructUATUplinkPacket(bool run_fec = true);

    uint8_t decoded_payload[RawUATUplinkPacket::kUplinkMessagePayloadNumBytes] = {0};

    bool is_valid = false;
    RawUATUplinkPacket raw;
};
