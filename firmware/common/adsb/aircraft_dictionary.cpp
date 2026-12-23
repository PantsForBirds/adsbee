#include "aircraft_dictionary.hh"

#include <cmath>

#include "awb_utils.h"
#include "comms.hh"  // For debug logging.
#include "crc.hh"
#include "decode_utils.hh"
#include "fixedmath/fixed_math.hpp"
#include "geo_utils.hh"
#include "hal.hh"
#include "macros.hh"
#include "mode_s_bit_errors.hh"
#include "nasa_cpr.hh"
#include "opendroneid.h"  // Vendored Open Drone ID codec (decode path only).
#include "unit_conversions.hh"

// This velocity determines the maximum distance an aircraft can jump between position updates without its new position
// needing a second sample to confirm it. This catches position reports that return as valid from the CPR decoder but
// are for an obviously incorrect position.
const uint32_t kCPRPositionFilterVelocityMps =
    1000;  // This is faster than the SR-71, so we're just catching really big jumps for now.

/**
 * ModeSAircraft
 */

ModeSAircraft::ModeSAircraft(uint32_t icao_address_in) : icao_address(icao_address_in & 0xFFFFFF) {
    uint8_t qualifier = (icao_address_in & kAddressQualifierMask) >> kAddressQualifierBitShift;
    if (qualifier != 0) {
        // Every message to a non-ICAO entry has its address type.
        position_address_type = velocity_address_type = static_cast<AddressType>(qualifier);
        cpr_address_type = last_address_type = qualifier;
    }
}

ModeSAircraft::AddressType ModeSAircraft::GetAddressType(const ModeSADSBPacket& packet) {
    if (packet.downlink_format == ModeSADSBPacket::kDownlinkFormatExtendedSquitter) {
        return kAddressTypeADSBICAO;
    }
    if (packet.downlink_format != ModeSADSBPacket::kDownlinkFormatExtendedSquitterNonTransponder) {
        return kAddressTypeModeS;
    }
    AddressType icao_type, other_type;
    switch (packet.ca_cf.code_format) {
        case 0:
            return kAddressTypeADSBICAONonTransponder;
        case 1:
            return kAddressTypeADSBOther;
        case 2:  // Fine TIS-B.
            icao_type = kAddressTypeTISBICAO;
            other_type = kAddressTypeTISBTrackFile;
            break;
        case 5:  // Fine TIS-B with a non-ICAO address.
            return kAddressTypeTISBOther;
        case 6:  // ADS-R.
            icao_type = kAddressTypeADSRICAO;
            other_type = kAddressTypeADSROther;
            break;
        default:  // 3 coarse TIS-B, 4 management messages, 7 reserved.
            return kAddressTypeInvalid;
    }
    // ME bit (0-indexed) of the ICAO/Mode A flag. Identification messages have none and use ICAO addresses.
    int16_t imf_bit = -1;
    uint16_t type_code = packet.type_code;
    if (type_code == 0 || (type_code >= 9 && type_code <= 18) || (type_code >= 20 && type_code <= 22)) {
        imf_bit = 7;  // Airborne position.
    } else if (type_code >= 5 && type_code <= 8) {
        imf_bit = 20;  // Surface position.
    } else if (type_code == 19) {
        uint8_t subtype = packet.GetNBitWordFromMessage(3, 5);
        imf_bit = subtype >= 1 && subtype <= 4 ? 8 : -1;  // Airborne velocity.
    } else if (type_code == 28) {
        imf_bit = packet.GetNBitWordFromMessage(3, 5) == 1 ? 55 : -1;  // Emergency status.
    } else if (type_code == 29) {
        imf_bit = 50;  // Target state and status.
    } else if (type_code == 31) {
        imf_bit = 55;  // Operational status.
    }
    return imf_bit >= 0 && packet.GetNBitWordFromMessage(1, imf_bit) ? other_type : icao_type;
}

bool ModeSAircraft::AcceptAddressType(AddressType type, uint16_t type_code, uint32_t timestamp_ms) {
    bool position_held = HasBitFlag(kBitFlagPositionValid) && type > position_address_type &&
                         timestamp_ms - last_position_update_ms < kAddressTypeHoldMs;
    bool is_position = type_code == 0 || (type_code >= 5 && type_code <= 18) || (type_code >= 20 && type_code <= 22);
    if (is_position) {
        if (position_held) {
            return false;
        }
        if (type != cpr_address_type) {
            ClearCPRPackets();  // Don't pair CPR packets from different sources.
            cpr_address_type = type;
        }
    } else if (type_code == ModeSADSBPacket::kTypeCodeAirborneVelocities) {
        if (last_velocity_update_ms != 0 && type > velocity_address_type &&
            timestamp_ms - last_velocity_update_ms < kAddressTypeHoldMs) {
            return false;
        }
        velocity_address_type = type;
    } else if (position_held) {
        return false;
    }
    last_address_type = type;
    return true;
}

ModeSAircraft::ModeSAircraft() {
    // memset(callsign, '\0', kCallSignMaxNumChars + 1);  // clear out callsign string, including extra EOS character
}

bool ModeSAircraft::CanDecodePosition() {
    // TODO: There could be a condition here where we temporarily lose packets when the MLAT counter wraps around and
    // the packet timestamps all get seen as 0ms, but this probably is not a big deal.
    if (!(last_odd_packet_.received_timestamp_ms > 0 && last_even_packet_.received_timestamp_ms > 0)) {
        CONSOLE_INFO("ModeSAircraft::DecodePosition",
                     "Unable to decode position without receiving an odd and even packet pair for ICAO 0x%lx.",
                     icao_address);
        return false;  // need both an even and an odd packet to be able to decode position
    }
    uint32_t cpr_interval_ms = MIN(last_odd_packet_.received_timestamp_ms - last_even_packet_.received_timestamp_ms,
                                   last_even_packet_.received_timestamp_ms - last_odd_packet_.received_timestamp_ms);
    if (cpr_interval_ms > GetMaxAllowedCPRIntervalMs(
                              MAX(last_odd_packet_.received_timestamp_ms, last_even_packet_.received_timestamp_ms))) {
        // Reject CPR packet pairings that are too far apart in time.
        WriteBitFlag(BitFlag::kBitFlagPositionValid,
                     false);  // keep last known good coordinates, but mark as invalid
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("ModeSAircraft::DecodePosition",
                        "CPR packet pair too far apart in time (%lu ms). Can't decode position.", cpr_interval_ms);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
        return false;
    }
    return true;
}

bool ModeSAircraft::DecodePosition(bool is_airborne, uint32_t ref_lat_awb32, uint32_t ref_lon_awb32,
                                   bool filter_cpr_position) {
    // WARNING: There are two separate timebases in play here! The timebase for CPR packet timestamps is the MLAT
    // timebase, while higher level aircraft dictionary info is in system time.

    if (!CanDecodePosition()) {
        // Can't try forcing a decode and seeing if it's valid, since we'll end up using a stale even or odd packet
        // pairing.
        return false;
    }

    uint32_t most_recent_received_timestamp_ms =
        MAX(last_even_packet_.received_timestamp_ms, last_odd_packet_.received_timestamp_ms);

    NASACPRDecoder::DecodedPosition result;
    bool result_valid = false;
    if (is_airborne) {
        // Airborne CPR decoding.
        result_valid =
            NASACPRDecoder::DecodeAirborneGlobalCPR({.odd = false,
                                                     .lat_cpr = last_even_packet_.n_lat,
                                                     .lon_cpr = last_even_packet_.n_lon,
                                                     .received_timestamp_ms = last_even_packet_.received_timestamp_ms},
                                                    {.odd = true,
                                                     .lat_cpr = last_odd_packet_.n_lat,
                                                     .lon_cpr = last_odd_packet_.n_lon,
                                                     .received_timestamp_ms = last_odd_packet_.received_timestamp_ms},
                                                    result);
    } else {
        // Surface CPR decoding.
        result_valid =
            NASACPRDecoder::DecodeSurfaceGlobalCPR({.odd = false,
                                                    .lat_cpr = last_even_packet_.n_lat,
                                                    .lon_cpr = last_even_packet_.n_lon,
                                                    .received_timestamp_ms = last_even_packet_.received_timestamp_ms},
                                                   {.odd = true,
                                                    .lat_cpr = last_odd_packet_.n_lat,
                                                    .lon_cpr = last_odd_packet_.n_lon,
                                                    .received_timestamp_ms = last_odd_packet_.received_timestamp_ms},
                                                   ref_lat_awb32, ref_lon_awb32, result);
    }

    if (!result_valid) {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("ModeSAircraft::DecodePosition",
                        "Can't decode position from packet pair that spans different latitude zones.");
#endif                 // ADSB_VERBOSE_PACKET_WARNINGS
        return false;  // Aircraft crossed between latitude zones, can't decode from this packet pair.
    }
    if (!AWBIsLatitude(result.lat_awb)) {
        return false;  // Not a latitude; a corrupted CPR packet got through CRC.
    }

#ifdef FILTER_CPR_POSITIONS
    if (filter_cpr_position) {
        // Calculate how far the aircraft has jumped since its last position update, and goof check it against a maximum
        // velocity value. Could use the aircraft's known velocity, but just using a very large value for now.
        uint32_t ms_since_last_track_update = most_recent_received_timestamp_ms - last_track_update_timestamp_ms;
        uint32_t max_distance_meters =
            kCPRPositionFilterVelocityMps * ms_since_last_track_update / 1000;  // mps to meters
        // Compare against the position before this update.
        uint32_t prev_lat_awb32 = lat_awb32_, prev_lon_awb32 = lon_awb32_;

        if (most_recent_received_timestamp_ms <= last_filter_received_timestamp_ms_) {
            // Don't allow calling DecodePosition() twice without a new packet to override the filter.
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
            CONSOLE_WARNING("ModeSAircraft::DecodePosition",
                            "Received CPR position update for ICAO 0x%lx, but timestamp %lu ms is not newer than last "
                            "filter received timestamp %lu ms.",
                            icao_address, most_recent_received_timestamp_ms, last_filter_received_timestamp_ms_);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
            return false;
        }

        last_filter_received_timestamp_ms_ = most_recent_received_timestamp_ms;

        // Store the updated position. A location jump can be "confirmed" with a subsequent update from near the new
        // candidate position. Thus, sudden jumps in position take two subsequent position updates that are relatively
        // close together in order to be reflected in the aircraft's position.
        lat_awb32_ = result.lat_awb;
        lon_awb32_ = result.lon_awb;

        // Note: Ignore position check during first position update, to allow recording aircraft position upon receiving
        // the first packet.
        if (HasBitFlag(BitFlag::kBitFlagPositionValid) &&
            IsDistanceGreaterThan(prev_lat_awb32, prev_lon_awb32, result.lat_awb, result.lon_awb,
                                  MAX(max_distance_meters, AircraftDictionary::kPositionFilterDeadbandMeters))) {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
            CONSOLE_WARNING(
                "ModeSAircraft::DecodePosition",
                "Filtered CPR position update for ICAO 0x%lx, distance %lu m exceeds max %lu m.", icao_address,
                CalculateGeoidalDistanceMetersAWB(prev_lat_awb32, prev_lon_awb32, result.lat_awb, result.lon_awb),
                max_distance_meters);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
            // Remember which packets produced this candidate so that they can't be used to confirm it.
            candidate_even_received_timestamp_ms_ = last_even_packet_.received_timestamp_ms;
            candidate_odd_received_timestamp_ms_ = last_odd_packet_.received_timestamp_ms;
            return false;  // Filter out CPR positions that are too far from the last known position.
        }
        if (candidate_even_received_timestamp_ms_ != 0 &&
            (last_even_packet_.received_timestamp_ms == candidate_even_received_timestamp_ms_ ||
             last_odd_packet_.received_timestamp_ms == candidate_odd_received_timestamp_ms_)) {
            // Close to a pending jump candidate but shares a packet with it, so it can't confirm it (a corrupted
            // packet gives the same bogus position with any partner). Wait for two new packets.
            return false;
        }
        candidate_even_received_timestamp_ms_ = 0;
        candidate_odd_received_timestamp_ms_ = 0;
    }
#endif

    WriteBitFlag(BitFlag::kBitFlagPositionValid, true);
    position_address_type = static_cast<AddressType>(cpr_address_type);
    latitude_awb = result.lat_awb;
    longitude_awb = result.lon_awb;
    last_track_update_timestamp_ms = most_recent_received_timestamp_ms;  // Update last track update timestamp.
    last_position_update_ms = get_time_since_boot_ms();

    return true;
}

/**
 * Returns the Wake Vortex category of the aircraft that sent a given ADS-B packet. Note that some categories have a
 * many to one mapping!
 * @param[in] packet ADS-B Packet to extract the EmitterCategory value from. Must be
 * @retval EmitterCategory that matches the combination of capability and type_code from the ADS-B packet, or
 * kEmitterCategoryInvalid if there is no matching wake vortex value.
 */
ADSBTypes::EmitterCategory ExtractCategory(const ModeSADSBPacket& packet) {
    uint8_t type_code = packet.GetNBitWordFromMessage(5, 0);
    uint8_t capability = packet.GetNBitWordFromMessage(3, 5);

    // Table 4.1 from The 1090Mhz Riddle (Junzi Sun), pg. 42.
    if (capability == 0) {
        return ADSBTypes::kEmitterCategoryNoCategoryInfo;
    }

    switch (type_code) {
        case 1:
            // EmitterCategory Set D.
            return ADSBTypes::kEmitterCategoryNoCategoryInfo;
            break;
        case 2:
            // EmitterCategory Set C.
            switch (capability) {
                case 1:
                    return ADSBTypes::kEmitterCategorySurfaceEmergencyVehicle;
                    break;
                case 2:
                    return ADSBTypes::kEmitterCategorySurfaceServiceVehicle;
                    break;
                case 3:
                    return ADSBTypes::kEmitterCategoryPointObstacle;  // Includes tethered balloons.
                    break;
                case 4:
                    return ADSBTypes::kEmitterCategoryClusterObstacle;
                    break;
                case 5:
                    return ADSBTypes::kEmitterCategoryLineObstacle;
                    break;
                case 6:
                case 7:
                    return ADSBTypes::kEmitterCategoryReserved;
                    break;
                default:
                    return ADSBTypes::kEmitterCategoryInvalid;
            }
            break;
        case 3:
            // EmitterCategory set B.
            switch (capability) {
                case 1:
                    return ADSBTypes::kEmitterCategoryGliderSailplane;
                    break;
                case 2:
                    return ADSBTypes::kEmitterCategoryLighterThanAir;
                    break;
                case 3:
                    return ADSBTypes::kEmitterCategoryParachutistSkydiver;
                    break;
                case 4:
                    return ADSBTypes::kEmitterCategoryUltralightHangGliderParaglider;
                    break;
                case 5:
                    return ADSBTypes::kEmitterCategoryReserved;
                    break;
                case 6:
                    return ADSBTypes::kEmitterCategoryUnmannedAerialVehicle;
                    break;
                case 7:
                    return ADSBTypes::kEmitterCategorySpaceTransatmosphericVehicle;
                    break;
                default:
                    return ADSBTypes::kEmitterCategoryInvalid;
            }
            break;
        case 4:
            // EmitterCategory set A.
            switch (capability) {
                case 1:
                    return ADSBTypes::kEmitterCategoryLight;
                    break;
                case 2:
                    return ADSBTypes::kEmitterCategoryMedium1;
                    break;
                case 3:
                    return ADSBTypes::kEmitterCategoryMedium2;
                    break;
                case 4:
                    return ADSBTypes::kEmitterCategoryHighVortexAircraft;
                    break;
                case 5:
                    return ADSBTypes::kEmitterCategoryHeavy;
                    break;
                case 6:
                    return ADSBTypes::kEmitterCategoryHighPerformance;
                    break;
                case 7:
                    return ADSBTypes::kEmitterCategoryRotorcraft;
                    break;
                default:
                    return ADSBTypes::kEmitterCategoryInvalid;
            }
            break;
        default:
            return ADSBTypes::kEmitterCategoryInvalid;
    }
}

bool ModeSAircraft::ApplyAircraftIDMessage(const ModeSADSBPacket& packet) {
    emitter_category = ExtractCategory(packet);
    emitter_category_raw = packet.GetNBitWordFromMessage(8, 0);
    transponder_capability = packet.ca_cf.capability;
    for (uint16_t i = 0; i < ModeSAircraft::kCallSignMaxNumChars; i++) {
        char callsign_char = LookupModeSCallsignChar(packet.GetNBitWordFromMessage(6, 8 + (6 * i)));
        callsign[i] = callsign_char;
    }

    return true;
}

bool ModeSAircraft::ApplySurfacePositionMessage(const ModeSADSBPacket& packet, uint32_t ref_lat_awb32,
                                                uint32_t ref_lon_awb32, bool filter_cpr_position,
                                                bool ref_position_valid) {
    SetAirGroundFromADSB(false, last_message_timestamp_ms);

    if (NICBitIsValid(ADSBTypes::kNICBitA) && NICBitIsValid(ADSBTypes::kNICBitC)) {
        // Assign NIC based on NIC supplement bits A (bit 0) and C (bit 2) and received TypeCode. DO-260C Table 2-11.
        switch ((packet.type_code << 3) | (nic_bits & 0b101)) {
            case (5 << 3) | 0b000:
                navigation_integrity_category = ADSBTypes::kROCLessThan7p5Meters;
                break;
            case (6 << 3) | 0b000:
                navigation_integrity_category = ADSBTypes::kROCLessThan25Meters;
                break;
            case (7 << 3) | 0b001:  // NIC_A=1, NIC_C=0: RC < 75m
                navigation_integrity_category = ADSBTypes::kROCLessThan75Meters;
                break;
            case (7 << 3) | 0b000:
                navigation_integrity_category = ADSBTypes::kROCLessThan0p1NauticalMiles;
                break;
            case (8 << 3) | 0b101:
                navigation_integrity_category = ADSBTypes::kROCLessThan0p2NauticalMiles;
                break;
            case (8 << 3) | 0b100:
                // Should be <0.3NM, but NIC value is shared with <0.6NM.
                navigation_integrity_category = ADSBTypes::kROCLessThan0p6NauticalMiles;
                break;
            case (8 << 3) | 0b001:
                navigation_integrity_category = ADSBTypes::kROCLessThan0p6NauticalMiles;
                break;
            case (8 << 3) | 0b000:
                navigation_integrity_category = ADSBTypes::kROCUnknown;
                break;
            default:
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
                CONSOLE_WARNING("AircraftDictionary::ApplySurfacePositionMessage",
                                "Unable to assign NIC with type code %d and nic bits %d for ICAO 0x%lx.",
                                packet.type_code, nic_bits, icao_address);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
                break;
        }
    }

    // ME[6-12] - Movement Subfield
    uint8_t movement = packet.GetNBitWordFromMessage(7, 5);
    speed_source = ADSBTypes::kSpeedSourceGroundSpeed;
    baro_vertical_rate_fpm = 0;
    gnss_vertical_rate_fpm = 0;
    // NOTE: We record speed as an integer value in kts, to make filtering multiplications faster on units without an
    // FPU. This also means that all of our reporting protocols use integer speed values. Surface position packets
    // include speed information with fractional values. We round these values to the nearest whole kt.
    if (movement == 0) {
        // No movement info available.
        WriteBitFlag(kBitFlagHorizontalSpeedValid, false);
    } else if (movement == 1) {
        // Aircraft stopped (ground speed = 0 kts).
        WriteBitFlag(kBitFlagHorizontalSpeedValid, true);
        speed_kts = 0;
    } else if (movement == 2) {
        // 0 kts < ground speed < 0.125 kt.
        WriteBitFlag(kBitFlagHorizontalSpeedValid, true);
        speed_kts = 0;  // Round down to 0kts since we keep speed_kts as an integer.
    } else if (movement >= 3 && movement <= 8) {
        // 0.125kts < ground speed < 1 kt.
        WriteBitFlag(kBitFlagHorizontalSpeedValid, true);
        speed_kts = 1;
    } else if (movement >= 9 && movement <= 12) {
        // 1 kt < ground speed < 2 kt.
        WriteBitFlag(kBitFlagHorizontalSpeedValid, true);
        // 0.25 kt steps.
        speed_kts = (movement - 9 + 2) / 4 + 1;  // Round up.
    } else if (movement >= 13 && movement <= 38) {
        // 2 kt < ground speed < 15 kt.
        WriteBitFlag(kBitFlagHorizontalSpeedValid, true);
        // 0.5 kt steps.
        speed_kts = (movement - 13 + 1) / 2 + 2;  // Round up.
    } else if (movement >= 39 && movement <= 93) {
        // 15 kt < ground speed < 70 kt.
        WriteBitFlag(kBitFlagHorizontalSpeedValid, true);
        // 1 kt steps.
        speed_kts = (movement - 39) + 15;
    } else if (movement >= 94 && movement <= 108) {
        // 70 kt < ground speed < 100 kt.
        WriteBitFlag(kBitFlagHorizontalSpeedValid, true);
        // 2 kt steps.
        speed_kts = (movement - 94) * 2 + 70;
    } else if (movement >= 109 && movement <= 123) {
        // 100 kt < ground speed < 175 kt.
        WriteBitFlag(kBitFlagHorizontalSpeedValid, true);
        // 5 kt steps.
        speed_kts = (movement - 109) * 5 + 100;
    } else if (movement == 124) {
        // 157 kt < ground speed.
        WriteBitFlag(kBitFlagHorizontalSpeedValid, true);
        // 5 kt steps.
        speed_kts = 175;
    } else if (movement == 125) {
        // Reserved for aircraft decelerating. Not yet defined.
        WriteBitFlag(kBitFlagHorizontalSpeedValid, false);
    } else if (movement == 126) {
        // Reserved for aircraft accelerating. Not yet defined.
        WriteBitFlag(kBitFlagHorizontalSpeedValid, false);
    } else if (movement == 127) {
        // Reserved for aircraft backing up. Not yet defined.
        WriteBitFlag(kBitFlagHorizontalSpeedValid, false);
    }

    // ME[13] - Status Bit for Heading / Ground Track
    bool ground_direction_is_valid = packet.GetNBitWordFromMessage(1, 12);
    WriteBitFlag(kBitFlagDirectionValid, ground_direction_is_valid);

    // ME[14-20] - Heading / Ground Track Subfield
    uint8_t heading_ground_track = packet.GetNBitWordFromMessage(7, 13);
    direction_deg = (heading_ground_track * 360) / 128.0f;  // Scale to degrees.

    // ME[21] - Reserved for ADS-R
    // This bit must be 0.
    bool reserved_for_adsr = packet.GetNBitWordFromMessage(1, 20);
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
    if (reserved_for_adsr) {
        CONSOLE_WARNING("AircraftDictionary::ApplySurfacePositionMessage",
                        "Received surface position message with ADS-R reserved bit set for ICAO 0x%lx.", icao_address);
    }
#else
    (void)reserved_for_adsr;  // Suppress unused variable warning in non-verbose mode.
#endif  // ADSB_VERBOSE_PACKET_WARNINGS

    // ME[22] - CPR Format
    bool odd = packet.GetNBitWordFromMessage(1, 21);

    // ME[23-39] - Encoded Latitude
    // ME[40-56] - Encoded Longitude
    SetCPRLatLon(packet.GetNBitWordFromMessage(17, 22), packet.GetNBitWordFromMessage(17, 39), odd,
                 packet.raw.GetTimestampMs());
    if (!CanDecodePosition()) {
        // Can't decode aircraft position, but this is not an error.
        return true;
    }
    if (!ref_position_valid) {
        // No valid reference position: surface CPR would resolve against a bogus reference and silently produce a
        // wrong position. Skip the position decode (the CPR frames above are cached for when a reference appears);
        // everything else in the message has been applied, so this is not an error.
        return true;
    }
    if (DecodeSurfacePosition(ref_lat_awb32, ref_lon_awb32, filter_cpr_position)) {
        // Position decode succeeded.
        WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedPosition, true);
    } else {
        // We should have been able to recover a position, but position decode failed. This happens if our position
        // filter algorithm rejects the decoded position result.
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("AircraftDictionary::ApplySurfacePositionMessage",
                        "Had valid packets, but aircraft position decode failed for ICAO 0x%lx.", icao_address);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
    }

    return true;
}

void ModeSAircraft::SetBaroAltitude(int32_t altitude_ft) {
    bool valid = altitude_ft > kAltitudeDecodeErrorInvalid;
    if (valid) {
        baro_altitude_ft = altitude_ft;
    } else if (altitude_source != ADSBTypes::kAltitudeSourceGNSS) {
        // The GNSS altitude was derived from the barometric altitude.
        WriteBitFlag(kBitFlagGNSSAltitudeValid, false);
        WriteBitFlag(kBitFlagUpdatedGNSSAltitude, true);
    }
    WriteBitFlag(kBitFlagBaroAltitudeValid, valid);
    WriteBitFlag(kBitFlagUpdatedBaroAltitude, true);
}

void ModeSAircraft::ApplyADSBBaroAltitude(const ModeSADSBPacket& packet) {
    // ME[8-19] - Barometric altitude with a Q bit or Gillham coded, all zeros when not available.
    // DO-260C 2.2.3.2.3.4.3.
    int32_t altitude_ft = AC12ToAltitudeFt(static_cast<uint16_t>(packet.GetNBitWordFromMessage(12, 8)));
    altitude_source = altitude_ft > kAltitudeDecodeErrorInvalid ? ADSBTypes::kAltitudeSourceBaro
                                                                : ADSBTypes::kAltitudeSourceNotAvailable;
    SetBaroAltitude(altitude_ft);
}

bool ModeSAircraft::ApplyNoPositionMessage(const ModeSADSBPacket& packet) {
    WriteBitFlag(kBitFlagPositionValid, false);  // The position subfields carry no information.
    ApplyADSBBaroAltitude(packet);
    return true;
}

bool ModeSAircraft::SetAirGroundFromModeS(bool airborne, int32_t altitude_ft, uint32_t timestamp_ms) {
    // As in readsb: replies have no parity check of their own, and some transponders report a wrong flight status.
    if (adsb_air_ground_heard_ && timestamp_ms - last_adsb_air_ground_ms < kADSBAirGroundHoldMs) {
        return false;
    }
    if (!airborne) {
        if (altitude_ft == INT32_MIN && HasBitFlag(kBitFlagBaroAltitudeValid)) {
            altitude_ft = baro_altitude_ft;
        }
        if (altitude_ft != INT32_MIN && altitude_ft > kMaxGroundAltitudeFt) {
            return false;
        }
    }
    WriteBitFlag(kBitFlagIsAirborne, airborne);
    air_ground_known_ = true;
    return true;
}

bool ModeSAircraft::ApplyAirbornePositionMessage(const ModeSADSBPacket& packet, bool filter_cpr_position) {
    SetAirGroundFromADSB(true, last_message_timestamp_ms);
    uint16_t type_code = packet.type_code;

    bool decode_successful = true;
    // ME[5-6] - Surveillance Status
    uint8_t surveillance_status = packet.GetNBitWordFromMessage(2, 5);
    switch (surveillance_status) {
        case 0:  // No condition.
            WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagAlert, false);
            WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagIdent, false);
            break;
        // NOTE: It's possible to have both an alert and an IDENT at the same time, but that can't be conveyed
        // through a single Airborne Position message.
        case 1:  // Permanent alert.
        case 2:  // Temporary alert.
            // Treat permanent and temporary alerts the same.
            WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagAlert, true);
            break;
        case 3:  // SPI condition.
            WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagIdent, true);
            break;
    }

    // ME[7] - NIC B Supplement (Formerly Single Antenna Flag). TIS-B and ADS-R carry the ICAO/Mode A flag here.
    if (!IsRebroadcast(GetAddressType(packet))) {
        WriteNICBit(ADSBTypes::kNICBitB, packet.GetNBitWordFromMessage(1, 7));
    }

    if (NICBitIsValid(ADSBTypes::kNICBitA) && NICBitIsValid(ADSBTypes::kNICBitB)) {
        // Assign NIC based on NIC supplement bits A (bit 0) and B (bit 1) and received TypeCode. DO-260C Table 2-11.
        // Version 1 has a single NIC supplement (NIC_A); ME[8] is the single antenna flag there, and NIC_A=1 selects
        // the rows that need NIC_A=NIC_B=1 in later versions. DO-260C Table N-16.
        uint8_t nic_ab = nic_bits & 0b011;
        if (adsb_version == 1) {
            nic_ab = (nic_bits & 0b001) ? 0b011 : 0b000;
        }
        switch ((type_code << 3) | nic_ab) {
            case (9 << 3) | 0b000:
                navigation_integrity_category = ADSBTypes::kROCLessThan7p5Meters;
                break;
            case (10 << 3) | 0b000:
                navigation_integrity_category = ADSBTypes::kROCLessThan25Meters;
                break;
            case (11 << 3) | 0b011:  // NIC_A=1, NIC_B=1: RC < 75m
                navigation_integrity_category = ADSBTypes::kROCLessThan75Meters;
                break;
            case (11 << 3) | 0b000:  // NIC_A=0, NIC_B=0: RC < 0.1NM
                navigation_integrity_category = ADSBTypes::kROCLessThan0p1NauticalMiles;
                break;
            case (12 << 3) | 0b000:
                navigation_integrity_category = ADSBTypes::kROCLessThan0p2NauticalMiles;
                break;
            case (13 << 3) | 0b010:  // NIC_A=0, NIC_B=1: RC < 0.3NM, but NIC value shared with <0.6NM.
            case (13 << 3) | 0b000:  // NIC_A=0, NIC_B=0: RC < 0.5NM, but NIC value shared with <0.6NM.
            case (13 << 3) | 0b001:  // NIC_A=1, NIC_B=0: not defined, NIC 6 like the other TC=13 combinations.
            case (13 << 3) | 0b011:  // NIC_A=1, NIC_B=1: RC < 0.6NM.
                navigation_integrity_category = ADSBTypes::kROCLessThan0p6NauticalMiles;
                break;
            case (14 << 3) | 0b000:
                navigation_integrity_category = ADSBTypes::kROCLessThan1NauticalMile;
                break;
            case (15 << 3) | 0b000:
                navigation_integrity_category = ADSBTypes::kROCLessThan2NauticalMiles;
                break;
            case (16 << 3) | 0b011:  // NIC_A=1, NIC_B=1: RC < 4NM
                navigation_integrity_category = ADSBTypes::kROCLessThan4NauticalMiles;
                break;
            case (16 << 3) | 0b000:  // NIC_A=0, NIC_B=0: RC < 8NM
                navigation_integrity_category = ADSBTypes::kROCLessThan8NauticalMiles;
                break;
            case (17 << 3) | 0b000:
                navigation_integrity_category = ADSBTypes::kROCLessThan20NauticalMiles;
                break;
            case (18 << 3) | 0b000:
                navigation_integrity_category = ADSBTypes::kROCUnknown;
                break;
            default:
                // Check for TypeCodes that can determine a NIC without needing to consult NIC supplement bits.
                // Version 3: TC=21 is NIC 7; TC=20/22 are refined by NIC supplement D from the Airborne Velocity
                // message, else the TYPE code's lowest NIC (DO-260C Tables 2-11, 2-28). Earlier versions: Table N-24.
                uint8_t nic_d = NICBitIsValid(ADSBTypes::kNICBitD0) ? (nic_bits >> ADSBTypes::kNICBitD0) & 0b11 : 0;
                switch (type_code) {
                    case 20:
                        // NIC 11 in versions 0-2. Version 3: NIC 8-11.
                        navigation_integrity_category =
                            adsb_version < 3 ? ADSBTypes::kROCLessThan7p5Meters
                                             : static_cast<ADSBTypes::NICRadiusOfContainment>(
                                                   ADSBTypes::kROCLessThan0p1NauticalMiles + nic_d);
                        break;
                    case 21:
                        // NIC 10 in versions 0-2. Version 3: NIC 7.
                        navigation_integrity_category = adsb_version < 3 ? ADSBTypes::kROCLessThan25Meters
                                                                         : ADSBTypes::kROCLessThan0p2NauticalMiles;
                        break;
                    case 22:
                        // NIC 0 in versions 0-2. Version 3: NIC 0 or 4-6.
                        navigation_integrity_category =
                            (adsb_version < 3 || nic_d == 0) ? ADSBTypes::kROCUnknown
                                                             : static_cast<ADSBTypes::NICRadiusOfContainment>(
                                                                   ADSBTypes::kROCLessThan4NauticalMiles + nic_d);
                        break;
                    default:
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
                        CONSOLE_WARNING("AircraftDictionary::ApplyAirbornePositionMessage",
                                        "Unable to assign NIC with type code %d and nic bits %d for ICAO 0x%lx.",
                                        type_code, nic_bits, icao_address);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
                        break;
                }
        }
    }

    // ME[8-19] - Encoded Altitude
    switch (packet.GetTypeCodeEnum()) {
        case ModeSADSBPacket::TypeCode::kTypeCodeAirbornePositionBaroAlt:
            ApplyADSBBaroAltitude(packet);
            break;
        case ModeSADSBPacket::TypeCode::kTypeCodeAirbornePositionGNSSAlt: {
            // GNSS height (HAE) uses the same Q bit / Gillham encoding as barometric altitude, not meters.
            // DO-260B 2.2.3.2.3.4.2.
            int32_t temp_gnss_altitude_ft =
                AC12ToAltitudeFt(static_cast<uint16_t>(packet.GetNBitWordFromMessage(12, 8)));
            if (temp_gnss_altitude_ft > kAltitudeDecodeErrorInvalid) {
                altitude_source = ADSBTypes::kAltitudeSourceGNSS;
                gnss_altitude_ft = temp_gnss_altitude_ft;
                WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid, true);
            } else {
                // All zeros (not available) or an invalid Gillham code.
                altitude_source = ADSBTypes::kAltitudeSourceNotAvailable;
                WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid, false);
            }
            WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedGNSSAltitude, true);
            break;
        }
        default:
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
            CONSOLE_WARNING("AircraftDictionary::ApplyAirbornePositionMessage",
                            "Received packet with unsupported type_code %d with ICAO 0x%lx.", packet.type_code,
                            icao_address);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
            return false;
    }

    // ME[20] - Time
    // TODO: figure out if we need this

    // ME[21] - CPR Format
    bool odd = packet.GetNBitWordFromMessage(1, 21);

    // ME[23-39] - Encoded Latitude
    // ME[40-56] - Encoded Longitude
    SetCPRLatLon(packet.GetNBitWordFromMessage(17, 22), packet.GetNBitWordFromMessage(17, 39), odd,
                 packet.raw.GetTimestampMs());
    if (!CanDecodePosition()) {
        // Can't decode aircraft position, but this is not an error. Return decode_successful in case there were
        // other errors.
        return decode_successful;
    }
    if (DecodeAirbornePosition(filter_cpr_position)) {
        // Position decode succeeded.
        WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedPosition, true);
    } else {
        // We should have been able to recover a position, but position decode failed. This happens if our position
        // filter algorithm rejects the decoded position result.
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("AircraftDictionary::ApplyAirbornePositionMessage",
                        "Had valid packets, but aircraft position decode failed for ICAO 0x%lx.", icao_address);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
    }

    return decode_successful;
}

bool ModeSAircraft::ApplyAirborneVelocitiesMessage(const ModeSADSBPacket& packet) {
    SetAirGroundFromADSB(true, last_message_timestamp_ms);
    bool decode_successful = true;

    // Decode horizontal velocity.
    ModeSADSBPacket::AirborneVelocitiesSubtype subtype =
        static_cast<ModeSADSBPacket::AirborneVelocitiesSubtype>(packet.GetNBitWordFromMessage(3, 5));
    bool is_supersonic = false;
    // Speed and direction subfields can each be flagged as not available by the transmitter.
    bool horizontal_speed_available = false;
    bool direction_available = false;
    switch (subtype) {
        case ModeSADSBPacket::AirborneVelocitiesSubtype::kAirborneVelocitiesGroundSpeedSupersonic:
            is_supersonic = true;
            [[fallthrough]];  // Cascade into ground speed calculation.
        case ModeSADSBPacket::AirborneVelocitiesSubtype::kAirborneVelocitiesGroundSpeedSubsonic: {
            // Ground speed calculation.
            int v_ew_kts_plus_1 = static_cast<int>(packet.GetNBitWordFromMessage(10, 14));
            int v_ns_kts_plus_1 = static_cast<int>(packet.GetNBitWordFromMessage(10, 25));
            if (v_ew_kts_plus_1 == 0 || v_ns_kts_plus_1 == 0) {
                speed_source = ADSBTypes::kSpeedSourceNotAvailable;
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
                CONSOLE_WARNING("AircraftDictionary::ApplyAirborneVelocitiesMessage",
                                "Ground speed not available for ICAO 0x%lx.", icao_address);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
            } else {
                speed_source = ADSBTypes::kSpeedSourceGroundSpeed;
                bool direction_is_east_to_west = static_cast<bool>(packet.GetNBitWordFromMessage(1, 13));
                int32_t v_x_kts = (v_ew_kts_plus_1 - 1) * (direction_is_east_to_west ? -1 : 1);
                bool direction_is_north_to_south = static_cast<bool>(packet.GetNBitWordFromMessage(1, 24));
                int32_t v_y_kts = (v_ns_kts_plus_1 - 1) * (direction_is_north_to_south ? -1 : 1);
                if (is_supersonic) {
                    v_x_kts *= 4;
                    v_y_kts *= 4;
                }
                CalculateTrackAndSpeedFromNEVelocities(v_y_kts, v_x_kts, direction_deg, speed_kts);
                horizontal_speed_available = true;
                direction_available = true;
            }
            break;
        }
        case ModeSADSBPacket::AirborneVelocitiesSubtype::kAirborneVelocitiesAirspeedSupersonic: {
            is_supersonic = true;
            [[fallthrough]];  // Cascade into airspeed calculation.
        }
        case ModeSADSBPacket::AirborneVelocitiesSubtype::kAirborneVelocitiesAirspeedSubsonic: {
            int airspeed_kts_plus_1 = static_cast<int>(packet.GetNBitWordFromMessage(10, 25));
            if (airspeed_kts_plus_1 == 0) {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
                CONSOLE_WARNING("AircraftDictionary::ApplyAirborneVelocitiesMessage",
                                "Airspeed not available for ICAO 0x%lx.", icao_address);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
            } else {
                speed_kts = (airspeed_kts_plus_1 - 1) * (is_supersonic ? 4 : 1);
                bool is_true_airspeed = static_cast<bool>(packet.GetNBitWordFromMessage(1, 24));
                speed_source =
                    is_true_airspeed ? ADSBTypes::kSpeedSourceAirspeedTrue : ADSBTypes::kSpeedSourceAirspeedIndicated;
                horizontal_speed_available = true;
            }
            // ME[14] - Heading Status: the heading subfield is only valid if this bit is set. DO-260B 2.2.3.2.6.3.6.
            if (packet.GetNBitWordFromMessage(1, 13)) {
                direction_deg = static_cast<float>(fixedmath::fixed_t(packet.GetNBitWordFromMessage(10, 14) * 360) /
                                                   fixedmath::fixed_t(1024));
                direction_available = true;
            }

            break;
        }
        default:
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
            CONSOLE_ERROR("AircraftDictionary::ApplyAirborneVelocitiesMessage",
                          "Encountered invalid airborne velocities message subtype %d (valid values are 1-4).",
                          subtype);
#endif                    // ADSB_VERBOSE_PACKET_WARNINGS
            return true;  // Reserved subtype (0, 5-7): nothing to apply.
    }
    // ME[11-13] - NACv (NUCr in version 0, same values), the only source of airborne NACv. DO-260C 2.2.3.2.6.1.5,
    // N.2.3.8, Table N-26. TIS-B velocity messages carry NACp here instead (DO-260C 2.2.17.3.4.4).
    bool is_tisb = packet.downlink_format == ModeSADSBPacket::kDownlinkFormatExtendedSquitterNonTransponder &&
                   (packet.ca_cf.code_format == 2 || packet.ca_cf.code_format == 5);
    if (!is_tisb) {
        navigation_accuracy_category_velocity =
            static_cast<ADSBTypes::NACHorizontalVelocityError>(packet.GetNBitWordFromMessage(3, 10));
    }

    // Latching bit flags. Don't report stale or placeholder values when the subfields are flagged as not available.
    WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagDirectionValid, direction_available);
    WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagHorizontalSpeedValid, horizontal_speed_available);
    // Non-latching bit flags.
    WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedDirection, true);
    WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedHorizontalSpeed, true);
    last_velocity_update_ms = get_time_since_boot_ms();

    // Decode vertical rate. All zeros: not available, which marks the last rate of either source invalid.
    int vertical_rate_magnitude_fpm = packet.GetNBitWordFromMessage(9, 37);
    bool vertical_rate_available = vertical_rate_magnitude_fpm != 0;
    bool vertical_rate_is_baro = packet.GetNBitWordFromMessage(1, 35) == ADSBTypes::kVerticalRateSourceBaro;
    if (vertical_rate_available) {
        int32_t vertical_rate_fpm =
            (vertical_rate_magnitude_fpm - 1) * 64 * (packet.GetNBitWordFromMessage(1, 36) ? -1 : 1);
        (vertical_rate_is_baro ? baro_vertical_rate_fpm : gnss_vertical_rate_fpm) = vertical_rate_fpm;
        WriteBitFlag(vertical_rate_is_baro ? kBitFlagUpdatedBaroVerticalRate : kBitFlagUpdatedGNSSVerticalRate, true);
    }
    WriteBitFlag(kBitFlagBaroVerticalRateValid, vertical_rate_available && vertical_rate_is_baro);
    WriteBitFlag(kBitFlagGNSSVerticalRateValid, vertical_rate_available && !vertical_rate_is_baro);

    // Decode altitude difference between GNSS and barometric altitude.
    // ME[49] - Difference From Baro Altitude Sign, ME[50-56] - Difference From Baro Altitude (7 bits, 25ft resolution).
    bool gnss_alt_below_baro_alt = static_cast<bool>(packet.GetNBitWordFromMessage(1, 48));
    uint16_t encoded_gnss_alt_baro_alt_difference_ft = static_cast<uint16_t>(packet.GetNBitWordFromMessage(7, 49));
    // ME[47-48] - NIC supplement D (version 3), sent when the difference bits are all zeros (not available); NIC
    // supplement A and NACv in TIS-B. DO-260C 2.2.3.2.6.1.16, 2.2.17.3.4.
    if (encoded_gnss_alt_baro_alt_difference_ft == 0 && !is_tisb) {
        uint8_t nic_d = packet.GetNBitWordFromMessage(2, 46);
        WriteNICBit(ADSBTypes::kNICBitD0, nic_d & 0b01);
        WriteNICBit(ADSBTypes::kNICBitD1, nic_d & 0b10);
    }
    // Only derive geometric altitude from a valid barometric altitude, never the reverse: the difference may be
    // unreliable when the transmitter has no barometric altitude (DO-260C N.4.2.4). All ones: the difference is at
    // least 3137.5ft, so the geometric altitude can't be derived from it (DO-260C N.4.2.4.a).
    bool difference_available =
        encoded_gnss_alt_baro_alt_difference_ft != 0 && encoded_gnss_alt_baro_alt_difference_ft != 0b1111111;
    if (altitude_source != ADSBTypes::kAltitudeSourceGNSS) {
        bool derived = difference_available && altitude_source == ADSBTypes::kAltitudeSourceBaro &&
                       HasBitFlag(kBitFlagBaroAltitudeValid);
        if (derived) {
            gnss_altitude_ft = baro_altitude_ft +
                               (encoded_gnss_alt_baro_alt_difference_ft - 1) * 25 * (gnss_alt_below_baro_alt ? -1 : 1);
            WriteBitFlag(kBitFlagUpdatedGNSSAltitude, true);
        }
        // Without a difference the last derived altitude is kept but no longer valid.
        WriteBitFlag(kBitFlagGNSSAltitudeValid, derived);
    }

    return decode_successful;
}

bool ModeSAircraft::ApplyAircraftStatusMessage(const ModeSADSBPacket& packet) {
    // TODO: Implement Airraft Status message decoding.
    return true;
}

bool ModeSAircraft::ApplyTargetStateAndStatusInfoMessage(const ModeSADSBPacket& packet) {
    // TODO: Implement Target State and Status Info message decoding.
    return true;
}

bool ModeSAircraft::ApplyAircraftOperationStatusMessage(const ModeSADSBPacket& packet) {
    // https://mode-s.org/1090mhz/content/ads-b/6-operation-status.html
    // https://mode-s.org/decode/content/ads-b/7-uncertainty.html
    //
    // Bit indexing: GetNBitWordFromMessage(n, k) reads n bits at ME offset k (0-indexed from
    // TypeCode MSB = message bit 33), so ME[k] = message bit (33+k).
    //
    // Three distinct formats exist depending on ADS-B version:
    //   v0 (DO-260): CC/OM are 4×4-bit group codes; ME[40-55] are all reserved.
    //   v1 (DO-260A): individual CC/OM flags; ME[40-55] carry NICa/NACp/BAQ/SIL/HRD.
    //   v2 (DO-260B): same as v1 + GVA replaces BAQ, SIL supplement at ME[54].
    //   v3 (DO-260C): same as v2, but NICbaro (ME[52]) is reserved.
    //
    // Version must be read first so all subsequent reads can be version-gated.

    // ME[5-7] - Subtype Code (0 = Airborne, 1 = Surface)
    ModeSADSBPacket::OperationStatusSubtype subtype =
        static_cast<ModeSADSBPacket::OperationStatusSubtype>(packet.GetNBitWordFromMessage(3, 5));

    // ME[40-42] - ADS-B Version Number (message bits 73-75). Present in v0 as reserved (=0).
    adsb_version = packet.GetNBitWordFromMessage(3, 40);

    // ME[8-23] Capacity Class Code and ME[24-39] Operational Mode Code: individual bit fields are
    // only defined for v1+. In v0, these 32 bits carry 4×4-bit group codes with different semantics.
    if (adsb_version >= 1) {
        // ME[8-23] - Capacity Class Code (v1+)
        // ME[11] - 1090ES In
        WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagHas1090ESIn, packet.GetNBitWordFromMessage(1, 11));
        // Other CC fields handled per-subtype below.

        // ME[24-39] - Operational Mode Code (v1+)
        // ME[26] - TCAS RA Active
        WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagTCASRA, packet.GetNBitWordFromMessage(1, 26));
        // ME[27] - IDENT Switch Active
        WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagIdent, packet.GetNBitWordFromMessage(1, 27));
        // ME[29] - Single Antenna Flag
        WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagSingleAntenna, packet.GetNBitWordFromMessage(1, 29));
        // ME[30-31] - System Design Assurance
        system_design_assurance = static_cast<ADSBTypes::SystemDesignAssurance>(packet.GetNBitWordFromMessage(2, 30));
    }

    // ME[43-55]: integrity and accuracy fields — only defined for v1+. In v0, all reserved.
    if (adsb_version >= 1) {
        // ME[43] - NIC Supplement A
        WriteNICBit(ADSBTypes::kNICBitA, packet.GetNBitWordFromMessage(1, 43));

        // ME[44-47] - Navigation Accuracy Category, Position (NACp)
        navigation_accuracy_category_position =
            static_cast<ADSBTypes::NACEstimatedPositionUncertainty>(packet.GetNBitWordFromMessage(4, 44));

        // ME[50-51] - Source Integrity Level (SIL), 2-bit base value.
        // ME[54] - SIL Supplement (SILs): only defined in v2. Extends SIL to 3 bits as (SILs<<2)|SIL.
        uint8_t sil_2bit = packet.GetNBitWordFromMessage(2, 50);
        uint8_t sil_supplement = (adsb_version >= 2) ? packet.GetNBitWordFromMessage(1, 54) : 0u;
        this->surveillance_integrity_level =
            static_cast<ADSBTypes::SILProbabilityOfExceedingNICRadiusOfContainmnent>((sil_supplement << 2) | sil_2bit);

        // ME[53] - Horizontal Reference Direction (HRD)
        WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagHeadingUsesMagneticNorth, packet.GetNBitWordFromMessage(1, 53));
    }

    // Subtype-specific fields.
    switch (subtype) {
        case ModeSADSBPacket::OperationStatusSubtype::kOperationStatusSubtypeAirborne:  // ST = 0
        {
            if (adsb_version >= 1) {
                // ME[10] - TCAS Operational. Version 1 defined this bit as "Not-TCAS", so it maps inversely.
                // DO-260C Table N-20.
                bool tcas_bit = packet.GetNBitWordFromMessage(1, 10);
                WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagTCASOperational, adsb_version == 1 ? !tcas_bit : tcas_bit);

                // ME[14] - Air Referenced Velocity (ARV) Report Capability - Ignored
                // ME[15] - Target State (TS) Report Capability - Ignored
                // ME[16-17] - Trajectory Change (TC) Report Capability - Ignored
                // ME[18] - UAT In (v2+, not defined in v1).
                if (adsb_version >= 2) {
                    WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagHasUATIn, packet.GetNBitWordFromMessage(1, 18));
                }

                // ME[52] - NIC Baro (v1 and v2 only; reserved in v3). DO-260C Figure 2-12, 2.2.3.2.7.2.15.
                if (adsb_version <= 2) {
                    navigation_integrity_category_baro =
                        static_cast<ADSBTypes::NICBarometricAltitudeIntegrity>(packet.GetNBitWordFromMessage(1, 52));
                }
            }

            // ME[48-49]: GVA (Geometric Vertical Accuracy) in v2. In v1 this field is BAQ (Barometric
            // Altitude Quality) which has a different encoding — do not store as GVA for v1.
            if (adsb_version >= 2) {
                geometric_vertical_accuracy = static_cast<ADSBTypes::GVA>(packet.GetNBitWordFromMessage(2, 48));
            }
            // ME[32-39] of the airborne OM don't carry NACv; it comes from the Airborne Velocity message. DO-260C
            // Table 2-55, Table N-27.

            break;
        }
        case ModeSADSBPacket::OperationStatusSubtype::kOperationStatusSubtypeSurface:  // ST = 1
        {
            if (adsb_version >= 1) {
                // ME[14] - B2 Low
                WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagIsClassB2GroundVehicle,
                             packet.GetNBitWordFromMessage(1, 14));
                // UAT In, NACv and NIC supplement C are not defined in the version 1 surface CC. DO-260C Table N-20.
                if (adsb_version >= 2) {
                    // ME[15] - UAT In
                    WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagHasUATIn, packet.GetNBitWordFromMessage(1, 15));
                    // ME[16-18] - NACv
                    navigation_accuracy_category_velocity =
                        static_cast<ADSBTypes::NACHorizontalVelocityError>(packet.GetNBitWordFromMessage(3, 16));
                    // ME[19] - NIC Supplement C
                    WriteNICBit(ADSBTypes::kNICBitC, packet.GetNBitWordFromMessage(1, 19));
                }

                // ME[20-23] Aircraft/Vehicle Length and Width Code
                switch (packet.GetNBitWordFromMessage(4, 20)) {
                    case 0:
                        length_m = 0;
                        width_m = 0;
                        break;
                    case 1:
                        length_m = 15;
                        width_m = 23;
                        break;
                    case 2:
                        length_m = 25;
                        width_m = 29;  // Rounded up from 28.5.
                        break;
                    case 3:
                        length_m = 25;
                        width_m = 34;
                        break;
                    case 4:
                        length_m = 35;
                        width_m = 33;
                        break;
                    case 5:
                        length_m = 35;
                        width_m = 38;
                        break;
                    case 6:
                        length_m = 45;
                        width_m = 40;  // Rounded up from 39.5.
                        break;
                    case 7:
                        length_m = 45;
                        width_m = 45;
                        break;
                    case 8:
                        length_m = 55;
                        width_m = 45;
                        break;
                    case 9:
                        length_m = 55;
                        width_m = 52;
                        break;
                    case 10:
                        length_m = 65;
                        width_m = 60;  // Rounded up from 59.5.
                        break;
                    case 11:
                        length_m = 65;
                        width_m = 67;
                        break;
                    case 12:
                        length_m = 75;
                        width_m = 73;  // Rounded up from 72.5.
                        break;
                    case 13:
                        length_m = 75;
                        width_m = 80;
                        break;
                    case 14:
                        length_m = 85;
                        width_m = 80;
                        break;
                    case 15:
                        length_m = 85;
                        width_m = 90;
                        break;
                }

                // ME[32-39] - GPS Antenna Offset (surface OM only; airborne uses ME[32-34] for NACv in v2).
                // ME[32-34] is the lateral offset (direction bit + 2 bit distance), ME[35-39] the longitudinal offset.
                // DO-260B 2.2.3.2.7.2.4.7.
                switch (packet.GetNBitWordFromMessage(3, 32)) {
                    case 0b000:  // No data.
                        break;
                    case 0b001:  // 2 meters left of roll axis.
                        gnss_antenna_offset_right_of_reference_point_m = -2;
                        break;
                    case 0b010:  // 4 meters left of roll axis.
                        gnss_antenna_offset_right_of_reference_point_m = -4;
                        break;
                    case 0b011:  // 6 meters left of roll axis.
                        gnss_antenna_offset_right_of_reference_point_m = -6;
                        break;
                    case 0b100:  // Centered on roll axis.
                        gnss_antenna_offset_right_of_reference_point_m = 0;
                        break;
                    case 0b101:  // 2 meters right of roll axis.
                        gnss_antenna_offset_right_of_reference_point_m = 2;
                        break;
                    case 0b110:  // 4 meters right of roll axis.
                        gnss_antenna_offset_right_of_reference_point_m = 4;
                        break;
                    case 0b111:  // 6 meters right of roll axis.
                        gnss_antenna_offset_right_of_reference_point_m = 6;
                        break;
                }

                // ME[52] - Track Angle / Heading for Surface Position Messages
                WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagDirectionIsHeading, packet.GetNBitWordFromMessage(1, 52));
            }

            break;
        }
        default:
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
            CONSOLE_ERROR("AircraftDictionary::ApplyAircraftOperationStatusMessage",
                          "Received unsupported Operation Status (TC=31) message subtype %d. Expected 0 or 1.",
                          subtype);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
            return false;
    }
    return true;
}

/**
 * UATAircraft
 */
UATAircraft::UATAircraft(uint32_t icao_address_in) : icao_address(icao_address_in) {};
UATAircraft::~UATAircraft() {};

bool UATAircraft::DecodePosition(const DecodedUATADSBPacket::UATStateVector& state_vector, bool filter_position) {
    const uint32_t candidate_lat_awb32 = UATLatAWBToAWB32(state_vector.latitude_awb);
    const uint32_t candidate_lon_awb32 = UATLonAWBToAWB32(state_vector.longitude_awb);
#ifdef FILTER_CPR_POSITIONS
    if (filter_position) {
        // Calculate how far the aircraft has jumped since its last position update, and goof check it against a maximum
        // velocity value. Could use the aircraft's known velocity, but just using a very large value for now.
        // NOTE: This calculation assumes that the aicraft's last_message_timestamp_ms has already been updated to
        // reflect the timestamp of the current packet being processed.
        uint32_t ms_since_last_track_update = last_message_timestamp_ms - last_track_update_timestamp_ms;
        uint32_t max_distance_meters =
            kCPRPositionFilterVelocityMps * ms_since_last_track_update / 1000;  // mps to meters

        uint32_t prev_lat_awb32 = lat_awb32_, prev_lon_awb32 = lon_awb32_;

        if (last_message_timestamp_ms <= last_filter_received_timestamp_ms_) {
            // Don't allow calling DecodePosition() twice without a new packet to override the filter.
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
            CONSOLE_WARNING("UATAircraft::DecodePosition",
                            "Received state vector for ICAO 0x%lx, but timestamp %lu ms is not newer than last "
                            "filter received timestamp %lu ms.",
                            icao_address, last_message_timestamp_ms, last_filter_received_timestamp_ms_);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
            return false;
        }

        last_filter_received_timestamp_ms_ = last_message_timestamp_ms;

        // Store the updated position. A location jump can be "confirmed" with a subsequent update from near the new
        // candidate position. Thus, sudden jumps in position take two subsequent position updates that are relatively
        // close together in order to be reflected in the aircraft's position.
        lat_awb32_ = candidate_lat_awb32;
        lon_awb32_ = candidate_lon_awb32;

        // Note: Ignore position check during first position update, to allow recording aircraft position upon receiving
        // the first packet.
        if (HasBitFlag(BitFlag::kBitFlagPositionValid) &&
            IsDistanceGreaterThan(prev_lat_awb32, prev_lon_awb32, candidate_lat_awb32, candidate_lon_awb32,
                                  MAX(max_distance_meters, AircraftDictionary::kPositionFilterDeadbandMeters))) {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
            CONSOLE_WARNING("UATAircraft::DecodePosition",
                            "Filtered position update for ICAO 0x%lx, distance %lu m exceeds max %lu m.", icao_address,
                            CalculateGeoidalDistanceMetersAWB(prev_lat_awb32, prev_lon_awb32, candidate_lat_awb32,
                                                              candidate_lon_awb32),
                            max_distance_meters);
#endif                     // ADSB_VERBOSE_PACKET_WARNINGS
            return false;  // Filter out CPR positions that are too far from the last known position.
        }
    }
#endif

    WriteBitFlag(BitFlag::kBitFlagPositionValid, true);
    latitude_awb = candidate_lat_awb32;
    longitude_awb = candidate_lon_awb32;
    last_track_update_timestamp_ms = last_message_timestamp_ms;  // Update last track update timestamp.
    last_position_update_ms = last_message_timestamp_ms;         // Local time for UAT.
    return true;
}

bool UATAircraft::ApplyUATADSBStateVector(const DecodedUATADSBPacket::UATStateVector& state_vector) {
    // Parse position.

    navigation_integrity_category = static_cast<ADSBTypes::NICRadiusOfContainment>(state_vector.nic);
    if (state_vector.latitude_awb == 0 && state_vector.longitude_awb == 0 && navigation_integrity_category == 0) {
        // Position information not available.
        WriteBitFlag(BitFlag::kBitFlagPositionValid, false);
    } else {
        if (DecodePosition(state_vector)) {
            WriteBitFlag(BitFlag::kBitFlagUpdatedPosition, true);
        }
    }


    // Parse altitue.
    if (state_vector.altitude_is_geometric_altitude) {
        int32_t temp_gnss_altitude_ft =
            DecodedUATADSBPacket::AltitudeEncodedToAltitudeFt(state_vector.altitude_encoded);
        if (temp_gnss_altitude_ft == INT32_MIN) {
            WriteBitFlag(BitFlag::kBitFlagGNSSAltitudeValid, false);
        } else {
            gnss_altitude_ft = temp_gnss_altitude_ft;
            WriteBitFlag(BitFlag::kBitFlagGNSSAltitudeValid, true);
        }
        WriteBitFlag(BitFlag::kBitFlagUpdatedGNSSAltitude, true);
    } else {
        int32_t temp_baro_altitude_ft =
            DecodedUATADSBPacket::AltitudeEncodedToAltitudeFt(state_vector.altitude_encoded);
        if (temp_baro_altitude_ft == INT32_MIN) {
            WriteBitFlag(BitFlag::kBitFlagBaroAltitudeValid, false);
        } else {
            baro_altitude_ft = temp_baro_altitude_ft;
            WriteBitFlag(BitFlag::kBitFlagBaroAltitudeValid, true);
        }
        WriteBitFlag(BitFlag::kBitFlagUpdatedBaroAltitude, true);
    }

    // AG state isn't stored directly, but is used to interpret other fields.
    ADSBTypes::AirGroundState ag_state = static_cast<ADSBTypes::AirGroundState>(state_vector.air_ground_state);
    switch (ag_state) {
        case ADSBTypes::kAirGroundStateOnGround:
            WriteBitFlag(BitFlag::kBitFlagIsAirborne, false);
            break;
        case ADSBTypes::kAirGroundStateAirborneSubsonic:
        case ADSBTypes::kAirGroundStateAirborneSupersonic:
        default:  // Put aircraft in the air by default.
            WriteBitFlag(BitFlag::kBitFlagIsAirborne, true);
            break;
    }
    ADSBTypes::DirectionType direction_type = DecodedUATADSBPacket::HorizontalVelocityToDirectionDegAndSpeedKts(
        state_vector.horizontal_velocity, state_vector.air_ground_state, direction_deg, speed_kts);
    WriteBitFlag(BitFlag::kBitFlagUpdatedDirection, true);
    WriteBitFlag(BitFlag::kBitFlagUpdatedHorizontalSpeed, true);
    last_velocity_update_ms = last_message_timestamp_ms;  // Local time for UAT.

    // Parse direction type and use it to set flags.
    bool direction_valid = false;
    switch (direction_type) {
        case ADSBTypes::kDirectionTypeTrueTrackAngle:
            WriteBitFlag(BitFlag::kBitFlagDirectionIsHeading, false);
            WriteBitFlag(BitFlag::kBitFlagHeadingUsesMagneticNorth, false);

            direction_valid = true;
            break;
        case ADSBTypes::kDirectionTypeMagneticHeading:
            WriteBitFlag(BitFlag::kBitFlagDirectionIsHeading, true);
            WriteBitFlag(BitFlag::kBitFlagHeadingUsesMagneticNorth, true);

            direction_valid = true;
            break;
        case ADSBTypes::kDirectionTypeTrueHeading:
            WriteBitFlag(BitFlag::kBitFlagDirectionIsHeading, true);
            WriteBitFlag(BitFlag::kBitFlagHeadingUsesMagneticNorth, false);

            direction_valid = true;
            break;
        default:
            // Heading not available.
            direction_valid = false;
    }
    WriteBitFlag(BitFlag::kBitFlagDirectionValid, direction_valid);
    // Speed and direction are independently valid (e.g. airborne zero velocity has a speed but no track).
    WriteBitFlag(BitFlag::kBitFlagHorizontalSpeedValid, speed_kts != INT32_MIN);

    if (ag_state == ADSBTypes::kAirGroundStateOnGround) {
        // Parse AV dimensions.
        int16_t width_m_temp;
        int16_t length_m_temp;
        // The return value is only the Position Offset Applied flag; the field is always A/V length and width.
        DecodedUATADSBPacket::DecodeAVDimensions(state_vector.aircraft_length_width_code, width_m_temp, length_m_temp);
        width_m = width_m_temp;
        length_m = length_m_temp;
    }
    // Parse vertical rate. Not available (or on the ground) marks the last rate of either source invalid.
    int32_t vertical_rate_fpm_temp;
    ADSBTypes::VerticalRateSource vertical_rate_source = DecodedUATADSBPacket::VerticalVelocityToVerticalRateFpm(
        state_vector.vertical_velocity, state_vector.air_ground_state, vertical_rate_fpm_temp);
    bool baro_vertical_rate_valid =
        vertical_rate_fpm_temp != INT32_MIN && vertical_rate_source == ADSBTypes::kVerticalRateSourceBaro;
    bool gnss_vertical_rate_valid =
        vertical_rate_fpm_temp != INT32_MIN && vertical_rate_source == ADSBTypes::kVerticalRateSourceGNSS;
    if (baro_vertical_rate_valid) {
        baro_vertical_rate_fpm = vertical_rate_fpm_temp;
        WriteBitFlag(BitFlag::kBitFlagUpdatedBaroVerticalRate, true);
    } else if (gnss_vertical_rate_valid) {
        gnss_vertical_rate_fpm = vertical_rate_fpm_temp;
        WriteBitFlag(BitFlag::kBitFlagUpdatedGNSSVerticalRate, true);
    }
    WriteBitFlag(BitFlag::kBitFlagBaroVerticalRateValid, baro_vertical_rate_valid);
    WriteBitFlag(BitFlag::kBitFlagGNSSVerticalRateValid, gnss_vertical_rate_valid);

    return true;
}
bool UATAircraft::ApplyUATADSBModeStatus(const DecodedUATADSBPacket::UATModeStatus& mode_status) {
    // Callsign field: could be ID or squawk.
    char callsign_temp[UATAircraft::kCallSignMaxNumChars + 1] = {0};

    // Extract callsign and emitter category.
    uint16_t temp = mode_status.emitter_category_and_callsign_chars_1_2;
    emitter_category_raw = temp / 1600;
    emitter_category = static_cast<ADSBTypes::EmitterCategory>(emitter_category_raw);
    temp %= 1600;
    callsign_temp[0] = LookupUATCallsignChar(temp / 40);
    temp %= 40;
    callsign_temp[1] = LookupUATCallsignChar(temp);

    temp = mode_status.callsign_chars_3_4_5;
    callsign_temp[2] = LookupUATCallsignChar(temp / 1600);
    temp %= 1600;
    callsign_temp[3] = LookupUATCallsignChar(temp / 40);
    temp %= 40;
    callsign_temp[4] = LookupUATCallsignChar(temp);

    temp = mode_status.callsign_chars_6_7_8;
    callsign_temp[5] = LookupUATCallsignChar(temp / 1600);
    temp %= 1600;
    callsign_temp[6] = LookupUATCallsignChar(temp / 40);
    temp %= 40;
    callsign_temp[7] = LookupUATCallsignChar(temp);

    if (mode_status.csid) {
        // Callsign field encodes an ID (alphanumeric callsign). A leading '\0' means not available or reserved: keep
        // the last known callsign.
        if (callsign_temp[0] != '\0') {
            strncpy(callsign, callsign_temp, UATAircraft::kCallSignMaxNumChars);
            callsign[UATAircraft::kCallSignMaxNumChars] = '\0';
        }
    } else {
        // Callsign field encodes a squawk code. Squawk digits are 0-7, so ignore a malformed field.
        uint16_t squawk_temp = 0;
        bool squawk_valid = true;
        for (uint16_t i = 0; i < kSquawkNumDigits; i++) {
            if (callsign_temp[i] < '0' || callsign_temp[i] > '7') {
                squawk_valid = false;
                break;
            }
            squawk_temp = squawk_temp * 10 + (callsign_temp[i] - '0');
        }
        // Intentionally keep the previously received squawk (or kSquawkCodeNotYetReceived) when the field is
        // malformed, rather than overwriting it with a bogus value.
        if (squawk_valid) {
            squawk = squawk_temp;
        }
    }

    // Emergency / Priority Status
    emergency_priority_status =
        static_cast<UATAircraft::EmergencyPriorityStatus>(mode_status.emergency_priority_status);

    // UAT MOPs version.
    uat_version = mode_status.uat_version;

    // Surveillance Integrity Level
    surveillance_integrity_level =
        static_cast<ADSBTypes::SILProbabilityOfExceedingNICRadiusOfContainmnent>(mode_status.sil);

    // Transmit Message Start Opportunity (MSO)
    transmit_mso = mode_status.transmit_mso;

    // NACp
    navigation_accuracy_category_position = static_cast<ADSBTypes::NACEstimatedPositionUncertainty>(mode_status.nac_p);

    // NACv
    navigation_accuracy_category_velocity = static_cast<ADSBTypes::NACHorizontalVelocityError>(mode_status.nac_v);

    // NICbaro
    navigation_integrity_category_baro = static_cast<ADSBTypes::NICBarometricAltitudeIntegrity>(mode_status.nic_baro);

    // Capability codes
    raw_capability_codes = mode_status.capability_codes;
    // Has CDTI traffic display capability.
    WriteBitFlag(UATAircraft::kBitFlagHasCDTI, raw_capability_codes & 0b10);
    if (raw_capability_codes & 0b01) {
        // Has TCAS/ACAS installed and operational.
        WriteBitFlag(UATAircraft::kBitFlagTCASOperational, true);
    } else {
        // Does not have TCAS/ACAS installed and operational.
        WriteBitFlag(UATAircraft::kBitFlagTCASOperational, false);
    }

    // Operational modes
    raw_operational_modes = mode_status.operational_modes;
    WriteBitFlag(UATAircraft::kBitFlagTCASRA, raw_operational_modes & 0b100);
    WriteBitFlag(UATAircraft::kBitFlagIdent, raw_operational_modes & 0b10);
    WriteBitFlag(UATAircraft::kBitFlagReceivingATCServices, raw_operational_modes & 0b1);

    // True / Magnetic Heading
    WriteBitFlag(UATAircraft::kBitFlagHeadingUsesMagneticNorth, mode_status.heading_uses_magnetic_north);

    return true;
}
bool UATAircraft::ApplyUATADSBTargetState(const DecodedUATADSBPacket::UATTargetState& target_state) { return true; }
bool UATAircraft::ApplyUATADSBTrajectoryChange(const DecodedUATADSBPacket::UATTrajectoryChange& trajectory_change) {
    return true;
}
bool UATAircraft::ApplyUATADSBAuxiliaryStateVector(
    const DecodedUATADSBPacket::UATStateVector& state_vector,
    const DecodedUATADSBPacket::UATAuxiliaryStateVector& auxiliary_state_vector) {
    // Need to refer to the state vector in order to see what type of altitude the secondary altitude is.
    if (state_vector.altitude_is_geometric_altitude) {
        // Primary altitude is gnss, so secondary altitude must be baro.
        int32_t temp_baro_altitude_ft =
            DecodedUATADSBPacket::AltitudeEncodedToAltitudeFt(auxiliary_state_vector.secondary_altitude_encoded);
        if (temp_baro_altitude_ft == INT32_MIN) {
            WriteBitFlag(BitFlag::kBitFlagBaroAltitudeValid, false);
        } else {
            baro_altitude_ft = temp_baro_altitude_ft;
            WriteBitFlag(BitFlag::kBitFlagBaroAltitudeValid, true);
        }

    } else {
        // Primary altitude is baro, so secondary altitude must be gnss.
        int32_t temp_gnss_altitude_ft =
            DecodedUATADSBPacket::AltitudeEncodedToAltitudeFt(auxiliary_state_vector.secondary_altitude_encoded);
        if (temp_gnss_altitude_ft == INT32_MIN) {
            WriteBitFlag(BitFlag::kBitFlagGNSSAltitudeValid, false);
        } else {
            gnss_altitude_ft = temp_gnss_altitude_ft;
            WriteBitFlag(BitFlag::kBitFlagGNSSAltitudeValid, true);
        }
    }

    return true;
}

/**
 * Aircraft Dictionary
 */

void AircraftDictionary::Init() {
    dict.clear();  // Remove all aircraft from the unordered map.
}

uint32_t AircraftDictionary::TakeOverflowEvictionsToLog(uint32_t timestamp_ms) {
    if (overflow_evictions_ == 0 ||
        (overflow_logged_ && timestamp_ms - last_overflow_log_timestamp_ms_ < kOverflowLogIntervalMs)) {
        return 0;
    }
    uint32_t evictions = overflow_evictions_;
    overflow_evictions_ = 0;
    last_overflow_log_timestamp_ms_ = timestamp_ms;
    overflow_logged_ = true;
    return evictions;
}

void AircraftDictionary::Update(uint32_t timestamp_ms) {
    uint32_t evictions = TakeOverflowEvictionsToLog(timestamp_ms);
    if (evictions > 0) {
        CONSOLE_ERROR("AircraftDictionary", "Aircraft dictionary full (%u aircraft): removed %u oldest to make room.",
                      (unsigned)kMaxNumAircraft, (unsigned)evictions);
    }

#ifdef SWARM_RECORDING
    uint16_t num_swarm_aircraft = 0;
#endif
    uint16_t num_network_feed_aircraft = 0;
    baro_altitude.Clear();
    // Iterate over each key-value pair in the unordered_map. Prune if stale, update metrics if still fresh.
    for (auto it = dict.begin(); it != dict.end(); /* No increment here */) {
        uint32_t last_message_timestamp_ms =
            std::visit([](Aircraft& aircraft) -> uint32_t { return aircraft.last_message_timestamp_ms; }, it->second);

        const uint32_t prune_interval_ms =
            IsTestContact(it->second) ? kTestContactPruneIntervalMs : config_.aircraft_prune_interval_ms;
        if (timestamp_ms - last_message_timestamp_ms > prune_interval_ms) {
            // Aircraft entry is stale, remove it.

            // Reset lowest_aircraft_entry if it points to the aircraft being removed.
            if (lowest_aircraft_entry == &it->second) {
                lowest_aircraft_entry = nullptr;
            }

            it = dict.erase(it);  // Remove stale aircraft entry. Iterator is incremented to the next element.
        } else {
            // Check the type of the aircraft and count it.
            if (std::holds_alternative<ModeSAircraft>(it->second)) {
                metrics_counter_.num_mode_s_aircraft++;
            } else if (std::holds_alternative<UATAircraft>(it->second)) {
                metrics_counter_.num_uat_aircraft++;
            } else if (std::holds_alternative<RemoteIDAircraft>(it->second)) {
                metrics_counter_.num_remote_id_aircraft++;
            } else if (std::holds_alternative<ADSLAircraft>(it->second)) {
                metrics_counter_.num_adsl_aircraft++;
            } else if (std::holds_alternative<ContactAircraft>(it->second)) {
                metrics_counter_.num_contact_aircraft++;
            } else {
                // This should never happen.
                CONSOLE_ERROR("AircraftDictionary::Update", "Encountered aircraft entry with unknown type.");
            }
            if (MayReport(it->second, kTestMarkClear, /*network_feed=*/true)) num_network_feed_aircraft++;
            // Call UpdateMetrics on the underlying aircraft type, and catch up distances after the receiver moved.
            std::visit(
                [this](auto& aircraft) {
                    aircraft.UpdateMetrics();
                    if (aircraft.distance_reference_epoch != reference_epoch_) {
                        using T = std::remove_reference_t<decltype(aircraft)>;
                        // A new position goes into the range map. One measured again only because the receiver moved
                        // (every second for a GNSS receiver) wasn't heard again, so it doesn't count again.
                        const bool new_position = aircraft.distance_reference_epoch == kDistanceEpochStale;
                        UpdateDistanceAndBearing(aircraft, aircraft.HasBitFlag(T::kBitFlagPositionValid));
                        if (new_position) RecordRange(aircraft);
                    }
                    using T = std::remove_reference_t<decltype(aircraft)>;
                    if constexpr (std::is_same_v<T, ModeSAircraft> || std::is_same_v<T, UATAircraft>) {
                        baro_altitude.AddAircraft(aircraft);
                    }
                },
                it->second);
#ifdef SWARM_RECORDING
            if (swarm_recorder_ != nullptr && CountsAsAircraft(it->second)) {
                swarm_recorder_->MarkAircraft(it->first);
                num_swarm_aircraft++;
            }
#endif

            // Update lowest GNSS altitude if available.
            bool has_valid_gnss_altitude = false;
            int32_t current_gnss_altitude_ft = 0;
            if (auto* aircraft = std::get_if<ModeSAircraft>(&it->second)) {
                if (aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid)) {
                    // Don't trust Mode S Aircraft that are already on the ground to provide a reference location, since
                    // they need a reference location to be decoded! Rely on Mode S Aircraft in the air or other types
                    // of aircraft in the air or on the ground.
                    has_valid_gnss_altitude = aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne);
                    current_gnss_altitude_ft = aircraft->gnss_altitude_ft;
                }
            } else if (auto* aircraft = std::get_if<UATAircraft>(&it->second)) {
                if (aircraft->HasBitFlag(UATAircraft::BitFlag::kBitFlagGNSSAltitudeValid)) {
                    has_valid_gnss_altitude = true;
                    current_gnss_altitude_ft = aircraft->gnss_altitude_ft;
                }
            } else if (std::holds_alternative<RemoteIDAircraft>(it->second)) {
                // Remote ID drones fly low and close to the receiver, so they must not be used as the lowest-aircraft
                // position reference (which assumes an aircraft roughly overhead). Leave has_valid_gnss_altitude false.
            } else if (std::holds_alternative<ADSLAircraft>(it->second) ||
                       std::holds_alternative<ContactAircraft>(it->second)) {
                // ADS-L senders and contacts are mostly gliders, paragliders and drones close to the ground: not a
                // reference either.
            } else {
                CONSOLE_ERROR("AircraftDictionary::Update", "Encountered aircraft entry with unknown variant type.");
            }
            if (has_valid_gnss_altitude) {
                int32_t lowest_gnss_altitude_ft =
                    lowest_aircraft_entry
                        ? std::visit([](auto& a) { return a.gnss_altitude_ft; }, *lowest_aircraft_entry)
                        : INT32_MAX;
                if (current_gnss_altitude_ft < lowest_gnss_altitude_ft) {
                    lowest_aircraft_entry = &it->second;
                }
            }

            it++;  // Move to the next aircraft entry.
        }
    }

    // Update aggregate statistics.
    num_network_feed_aircraft_ = num_network_feed_aircraft;
#ifdef SWARM_RECORDING
    if (swarm_recorder_ != nullptr) swarm_recorder_->NoteAircraftCount(num_swarm_aircraft);
#endif
    address_parity_correction_attempts_ = 0;
    metrics = metrics_counter_;    // Swap counter values over to publicly visible values.
    metrics_counter_ = Metrics();  // Use default constructor to clear all values.
}

bool AircraftDictionary::GetLowestAircraftPosition(uint32_t& latitude_awb, uint32_t& longitude_awb,
                                                   int32_t& gnss_altitude_ft, int32_t& baro_altitude_ft,
                                                   float& heading_deg, int32_t& speed_kts) {
    if (!lowest_aircraft_entry) {
        return false;
    }

    if (auto* aircraft = std::get_if<ModeSAircraft>(lowest_aircraft_entry)) {
        if (!aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid)) {
            return false;
        }
        latitude_awb = aircraft->latitude_awb;
        longitude_awb = aircraft->longitude_awb;
        gnss_altitude_ft = aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid)
                               ? aircraft->gnss_altitude_ft
                               : INT32_MIN;
        baro_altitude_ft = aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid)
                               ? aircraft->baro_altitude_ft
                               : INT32_MIN;
        heading_deg =
            aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagDirectionValid) ? aircraft->direction_deg : NAN;
        speed_kts =
            aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagHorizontalSpeedValid) ? aircraft->speed_kts : NAN;
        return true;
    } else if (auto* aircraft = std::get_if<UATAircraft>(lowest_aircraft_entry)) {
        if (!aircraft->HasBitFlag(UATAircraft::BitFlag::kBitFlagPositionValid)) {
            return false;
        }
        latitude_awb = aircraft->latitude_awb;
        longitude_awb = aircraft->longitude_awb;
        gnss_altitude_ft = aircraft->HasBitFlag(UATAircraft::BitFlag::kBitFlagGNSSAltitudeValid)
                               ? aircraft->gnss_altitude_ft
                               : INT32_MIN;
        baro_altitude_ft = aircraft->HasBitFlag(UATAircraft::BitFlag::kBitFlagBaroAltitudeValid)
                               ? aircraft->baro_altitude_ft
                               : INT32_MIN;
        heading_deg =
            aircraft->HasBitFlag(UATAircraft::BitFlag::kBitFlagDirectionValid) ? aircraft->direction_deg : NAN;
        speed_kts =
            aircraft->HasBitFlag(UATAircraft::BitFlag::kBitFlagHorizontalSpeedValid) ? aircraft->speed_kts : NAN;
        return true;
    } else if (std::holds_alternative<RemoteIDAircraft>(*lowest_aircraft_entry) ||
               std::holds_alternative<ADSLAircraft>(*lowest_aircraft_entry) ||
               std::holds_alternative<ContactAircraft>(*lowest_aircraft_entry)) {
        // Remote ID and ADS-L aircraft and contacts are never used as a position reference (see
        // AircraftDictionary::Update), so this should not normally be reached; guard defensively.
        return false;
    } else {
        CONSOLE_ERROR("AircraftDictionary::GetLowestAircraftPosition",
                      "Encountered lowest_aircraft_entry with unknown variant type.");
        return false;
    }
}

bool AircraftDictionary::ContainsAircraft(uint32_t uid) const {
    auto itr = dict.find(uid);
    if (itr != dict.end()) {
        return true;
    }
    return false;
}

AircraftDictionary::AddressSourceRank AircraftDictionary::GetAddressSourceRank(const AircraftEntry& entry,
                                                                               uint32_t& icao_address) {
    if (const ModeSAircraft* ac = std::get_if<ModeSAircraft>(&entry)) {
        icao_address = ac->icao_address & 0xFFFFFF;
        switch (ac->GetAddressType()) {
            case ModeSAircraft::kAddressTypeADSBICAO:
            case ModeSAircraft::kAddressTypeADSBICAONonTransponder:
            case ModeSAircraft::kAddressTypeModeS:
                return kAddressSourceRankDirect;
            case ModeSAircraft::kAddressTypeADSRICAO:
                return kAddressSourceRankRebroadcast;
            case ModeSAircraft::kAddressTypeTISBICAO:
                return kAddressSourceRankTISB;
            default:
                return kAddressSourceRankUnique;
        }
    }
    if (const UATAircraft* ac = std::get_if<UATAircraft>(&entry)) {
        icao_address = ac->icao_address & 0xFFFFFF;
        switch (ac->GetAddressQualifier()) {
            case UATAircraft::kADSBTargetWithICAO24BitAddress:
                return kAddressSourceRankDirect;
            case UATAircraft::kTISBTargetWithICAO24BitAddress:
                return kAddressSourceRankTISB;
            default:
                return kAddressSourceRankUnique;
        }
    }
    if (const ADSLAircraft* ac = std::get_if<ADSLAircraft>(&entry);
        ac && ac->address_mapping == DecodedADSLPacket::kAddressMappingICAO) {
        icao_address = ac->address;
        return kAddressSourceRankADSL;
    }
    if (const ContactAircraft* ac = std::get_if<ContactAircraft>(&entry); ac && ac->HasICAOAddress()) {
        icao_address = ac->address;
        return kAddressSourceRankContact;
    }
    return kAddressSourceRankUnique;
}

bool AircraftDictionary::IsPreferredReportForAddress(uint32_t uid, uint32_t timestamp_ms, bool network_feed) const {
    auto itr = dict.find(uid);
    if (itr == dict.end()) {
        return false;
    }
    uint32_t icao_address = 0;
    if (GetAddressSourceRank(itr->second, icao_address) == kAddressSourceRankUnique) {
        return true;
    }

    // Every entry that can carry this ICAO address. The UAT address qualifier is part of the UID.
    const uint32_t candidate_uids[] = {
        Aircraft::ICAOToUID(icao_address, Aircraft::kAircraftTypeModeS),
        Aircraft::ICAOToUID(
            icao_address | (UATAircraft::kADSBTargetWithICAO24BitAddress << Aircraft::kAddressQualifierBitShift),
            Aircraft::kAircraftTypeUAT),
        Aircraft::ICAOToUID(
            icao_address | (UATAircraft::kTISBTargetWithICAO24BitAddress << Aircraft::kAddressQualifierBitShift),
            Aircraft::kAircraftTypeUAT),
        ADSLAircraft::AddressToUID(icao_address, DecodedADSLPacket::kAddressMappingICAO),
        ContactAircraft::AddressToUID(icao_address, SubGHzContact::kSourceCustom, SubGHzContact::kAddressICAO),
    };
    static_assert(SubGHzContact::kNumSources == 1, "Add a candidate for each contact source.");
    uint32_t best_uid = uid;
    bool best_fresh = false;
    int8_t best_rank = INT8_MAX;
    uint32_t best_position_age_ms = UINT32_MAX;
    for (uint32_t candidate_uid : candidate_uids) {
        auto candidate = dict.find(candidate_uid);
        if (candidate == dict.end()) {
            continue;
        }
        if (!MayReport(candidate->second, kTestMarkClear, network_feed)) {
            continue;  // Not on this feed, so it can't stand in for the others.
        }
        uint32_t candidate_icao = 0;
        int8_t rank = GetAddressSourceRank(candidate->second, candidate_icao);
        uint32_t position_age_ms = UINT32_MAX;  // No valid position.
        if (const ModeSAircraft* ac = std::get_if<ModeSAircraft>(&candidate->second);
            ac && ac->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid)) {
            position_age_ms = timestamp_ms - ac->last_position_update_ms;
        } else if (const UATAircraft* ac = std::get_if<UATAircraft>(&candidate->second);
                   ac && ac->HasBitFlag(UATAircraft::BitFlag::kBitFlagPositionValid)) {
            position_age_ms = timestamp_ms - ac->last_position_update_ms;
        } else if (const ADSLAircraft* ac = std::get_if<ADSLAircraft>(&candidate->second);
                   ac && ac->HasBitFlag(ADSLAircraft::BitFlag::kBitFlagPositionValid)) {
            position_age_ms = timestamp_ms - ac->last_position_update_ms;
        } else if (const ContactAircraft* ac = std::get_if<ContactAircraft>(&candidate->second);
                   ac && ac->HasBitFlag(ContactAircraft::BitFlag::kBitFlagPositionValid)) {
            position_age_ms = timestamp_ms - ac->last_position_update_ms;
        }
        bool fresh = position_age_ms <= kPreferredReportPositionFreshMs;
        // Fresh beats stale. Among fresh entries the better source wins, then the newer position. Among stale ones
        // the newer position wins, so an old direct ADS-B position can't pull the target back from a newer TIS-B one.
        bool better = (fresh != best_fresh) ? fresh
                      : fresh ? ((rank != best_rank) ? rank < best_rank : position_age_ms < best_position_age_ms)
                              : ((position_age_ms != best_position_age_ms) ? position_age_ms < best_position_age_ms
                                                                           : rank < best_rank);
        if (better) {
            best_uid = candidate_uid;
            best_fresh = fresh;
            best_rank = rank;
            best_position_age_ms = position_age_ms;
        }
    }
    return best_uid == uid;
}

namespace {
// Limits on how far a corrected frame may move an aircraft: a step plus a rate over the time since the last update.
constexpr uint32_t kCorrectionMaxAgeMs = 60e3;
constexpr uint32_t kCorrectionMaxReferenceAgeMs = 10e3;  // Older positions and velocities can't check a correction.
constexpr int32_t kCorrectionAltitudeStepFt = 300;
constexpr int32_t kCorrectionClimbRateFtPerS = 100;         // 6,000 ft/min.
constexpr int32_t kCorrectionPositionStepM = 926;           // 0.5 NM.
constexpr int32_t kCorrectionSpeedMPerS = 370;              // 720 kt.
constexpr int32_t kCorrectionDeadReckoningErrorMPerS = 60;  // Turns and speed changes since the last velocity.
constexpr int32_t kCorrectionSpeedStepKts = 20;
constexpr int32_t kCorrectionAccelerationKtsPerS = 5;
constexpr int32_t kCorrectionDirectionStepDeg = 20;
constexpr int32_t kCorrectionTurnRateDegPerS = 3;  // A standard rate turn.
// A corrected velocity frame may not mark these invalid: the track can't tell a wrong fix from "not available".
constexpr uint32_t kCorrectionKeptFlags = 1 << ModeSAircraft::kBitFlagBaroVerticalRateValid |
                                          1 << ModeSAircraft::kBitFlagGNSSVerticalRateValid |
                                          1 << ModeSAircraft::kBitFlagGNSSAltitudeValid;

// Degrees to 1/65536 turns, truncated. Negative angles wrap.
inline uint16_t DegToBam16(float deg) { return static_cast<uint16_t>(static_cast<int32_t>(deg * (65536.0f / 360.0f))); }

bool WithinStep(int32_t delta, int32_t step, int32_t rate_per_s, uint32_t elapsed_ms) {
    if (elapsed_ms > kCorrectionMaxAgeMs) {
        elapsed_ms = kCorrectionMaxAgeMs;
    }
    int64_t magnitude = delta < 0 ? -static_cast<int64_t>(delta) : delta;
    return magnitude * 1000 <= static_cast<int64_t>(step) * 1000 + static_cast<int64_t>(rate_per_s) * elapsed_ms;
}
}  // namespace

bool AircraftDictionary::AcceptCorrectedExtendedSquitter(DecodedModeSPacket& packet) {
    ModeSADSBPacket es(packet);
    ModeSAircraft::AddressType address_type = ModeSAircraft::GetAddressType(es);
    if (address_type == ModeSAircraft::kAddressTypeInvalid) {
        return false;
    }
    ModeSAircraft* aircraft = GetAircraftPtr<ModeSAircraft>(ModeSAircraft::AddressToUID(es.icao_address, address_type),
                                                            false);
    if (aircraft == nullptr) {
        return false;  // Corrected frames never start a track.
    }
    TrackFit fit = CheckAgainstTrack(es, *aircraft);
    // Only a fix the track agrees with changes the aircraft. Otherwise a one bit fix is still forwarded unless the
    // track disagrees; a two bit fix is not.
    if (fit != kTrackFits) {
        packet.raw.flags |= RawModeSPacket::kFlagSkipAircraftDictionary;
    }
    return fit == kTrackFits || (fit == kTrackUnknown && packet.num_corrected_bits < 2);
}

AircraftDictionary::TrackFit AircraftDictionary::CheckAgainstTrack(const ModeSADSBPacket& es,
                                                                   const ModeSAircraft& aircraft) {
    // Apply the frame to a copy of the aircraft and compare, in fixed point: the RP2040 has no FPU.
    uint32_t now_ms = get_time_since_boot_ms();
    ModeSAircraft trial = aircraft;
    trial.WriteBitFlag(ModeSAircraft::kBitFlagUpdatedBaroAltitude, false);
    trial.WriteBitFlag(ModeSAircraft::kBitFlagUpdatedPosition, false);
    trial.WriteBitFlag(ModeSAircraft::kBitFlagUpdatedHorizontalSpeed, false);
    uint16_t type_code = es.type_code;

    // Identification: the callsign and emitter category must match the ones the aircraft already has.
    if (type_code >= ModeSADSBPacket::kTypeCodeAircraftID && type_code < ModeSADSBPacket::kTypeCodeSurfacePosition) {
        if (strlen(aircraft.callsign) < ModeSAircraft::kCallSignMinNumChars) {
            return kTrackUnknown;
        }
        trial.ApplyAircraftIDMessage(es);
        return strcmp(trial.callsign, aircraft.callsign) == 0 &&
                       trial.emitter_category_raw == aircraft.emitter_category_raw
                   ? kTrackFits
                   : kTrackDisagrees;
    }

    // Airborne position: needs a recent position and altitude, and the frame must decode to both.
    if (type_code >= ModeSADSBPacket::kTypeCodeAirbornePositionBaroAlt &&
        type_code < ModeSADSBPacket::kTypeCodeAirborneVelocities) {
        uint32_t position_age_ms = now_ms - aircraft.last_position_update_ms;
        if (!aircraft.HasBitFlag(ModeSAircraft::kBitFlagPositionValid) ||
            !aircraft.HasBitFlag(ModeSAircraft::kBitFlagBaroAltitudeValid) ||
            position_age_ms > kCorrectionMaxReferenceAgeMs ||
            !trial.ApplyAirbornePositionMessage(es, config_.enable_cpr_position_filter) ||
            !trial.HasBitFlag(ModeSAircraft::kBitFlagUpdatedPosition) ||
            !trial.HasBitFlag(ModeSAircraft::kBitFlagUpdatedBaroAltitude) ||
            !trial.HasBitFlag(ModeSAircraft::kBitFlagBaroAltitudeValid)) {
            return kTrackUnknown;
        }
        // Altitude: a step plus a climb rate since the last message.
        if (!WithinStep(trial.baro_altitude_ft - aircraft.baro_altitude_ft, kCorrectionAltitudeStepFt,
                        kCorrectionClimbRateFtPerS, now_ms - aircraft.last_message_timestamp_ms)) {
            return kTrackDisagrees;
        }
        // Position: the miss from the dead reckoned position (speed times age along the direction) with a fresh
        // velocity, else from the last position. The bearing from the last position splits it along and across track.
        GeoReference last_position(aircraft.latitude_awb, aircraft.longitude_awb);
        uint32_t distance_m;
        uint16_t bearing_bam16;
        CalculateDistanceAndBearing(last_position, trial.latitude_awb, trial.longitude_awb, distance_m, bearing_bam16);
        int64_t along_m = distance_m;
        int64_t across_m = 0;
        int32_t position_rate_m_per_s = kCorrectionSpeedMPerS;
        if (aircraft.HasBitFlag(ModeSAircraft::kBitFlagHorizontalSpeedValid) &&
            aircraft.HasBitFlag(ModeSAircraft::kBitFlagDirectionValid) &&
            now_ms - aircraft.last_velocity_update_ms <= kCorrectionMaxReferenceAgeMs) {
            int32_t sin_q30, cos_q30;
            uint16_t off_track_bam16 = bearing_bam16 - DegToBam16(aircraft.direction_deg);
            SinCosQ30(static_cast<uint32_t>(off_track_bam16) << 16, sin_q30, cos_q30);
            int64_t dead_reckoning_m =
                static_cast<int64_t>(aircraft.speed_kts) * kMetersPerNauticalMile * position_age_ms / 3'600'000;
            along_m = ((distance_m * static_cast<int64_t>(cos_q30) + (1 << 29)) >> 30) - dead_reckoning_m;
            across_m = (distance_m * static_cast<int64_t>(sin_q30) + (1 << 29)) >> 30;
            position_rate_m_per_s = kCorrectionDeadReckoningErrorMPerS;
        }
        // WithinStep's bound on the squared miss, in mm: the step plus the rate times the age (at most 10 s here).
        int64_t limit_mm = static_cast<int64_t>(kCorrectionPositionStepM) * 1000 +
                           static_cast<int64_t>(position_rate_m_per_s) * position_age_ms;
        int64_t miss_m2 = along_m * along_m + across_m * across_m;
        return miss_m2 <= INT64_MAX / 1'000'000 && miss_m2 * 1'000'000 <= limit_mm * limit_mm ? kTrackFits
                                                                                              : kTrackDisagrees;
    }

    // Airborne velocity: speed and direction within a step plus a rate of change since the last velocity.
    if (type_code == ModeSADSBPacket::kTypeCodeAirborneVelocities) {
        uint32_t velocity_age_ms = now_ms - aircraft.last_velocity_update_ms;
        if (!aircraft.HasBitFlag(ModeSAircraft::kBitFlagHorizontalSpeedValid) ||
            !aircraft.HasBitFlag(ModeSAircraft::kBitFlagDirectionValid) ||
            velocity_age_ms > kCorrectionMaxReferenceAgeMs || !trial.ApplyAirborneVelocitiesMessage(es) ||
            !trial.HasBitFlag(ModeSAircraft::kBitFlagUpdatedHorizontalSpeed) ||
            !trial.HasBitFlag(ModeSAircraft::kBitFlagHorizontalSpeedValid) ||
            !trial.HasBitFlag(ModeSAircraft::kBitFlagDirectionValid) ||
            (aircraft.flags & ~trial.flags & kCorrectionKeptFlags)) {
            return kTrackUnknown;
        }
        // The turn either way around, -180 to 180 deg, in whole degrees truncated toward zero.
        int16_t turn_bam16 = static_cast<int16_t>(DegToBam16(trial.direction_deg) - DegToBam16(aircraft.direction_deg));
        int32_t turn_deg = turn_bam16 * 360 / 65536;
        return WithinStep(trial.speed_kts - aircraft.speed_kts, kCorrectionSpeedStepKts, kCorrectionAccelerationKtsPerS,
                          velocity_age_ms) &&
                       WithinStep(turn_deg, kCorrectionDirectionStepDeg, kCorrectionTurnRateDegPerS, velocity_age_ms)
                   ? kTrackFits
                   : kTrackDisagrees;
    }
    return kTrackUnknown;  // Other messages carry nothing to check against the track.
}

bool AircraftDictionary::CorrectAddressParityPacket(DecodedModeSPacket& packet) {
    uint16_t df = packet.downlink_format;
    bool has_altitude = df == DecodedModeSPacket::kDownlinkFormatShortRangeAirToAirSurveillance ||
                        df == DecodedModeSPacket::kDownlinkFormatAltitudeReply ||
                        df == DecodedModeSPacket::kDownlinkFormatLongRangeAirToAirSurveillance ||
                        df == DecodedModeSPacket::kDownlinkFormatCommBAltitudeReply;
    bool has_squawk = df == DecodedModeSPacket::kDownlinkFormatIdentityReply ||
                      df == DecodedModeSPacket::kDownlinkFormatCommBIdentityReply;
    if (!has_altitude && !has_squawk) {
        return false;  // DF=11 replies carry nothing to check.
    }
    if (address_parity_correction_budget_ == 0 ||
        address_parity_correction_attempts_ >= kMaxAddressParityCorrectionAttemptsPerUpdate) {
        metrics_counter_.corrected_frames[kCorrectionSkipped]++;
        return false;  // Bounds the time spent searching.
    }
    address_parity_correction_attempts_++;
    if (address_parity_correction_budget_ != kUnlimitedAddressParityCorrections) {
        address_parity_correction_budget_--;
    }
    uint16_t len_bits = packet.raw.buffer_len_bytes * kBitsPerByte;
    uint32_t now_ms = get_time_since_boot_ms();

    // Fewest flipped bits wins; among those, exactly one aircraft must fit.
    uint16_t best_num_bits = 3;
    uint16_t num_fits = 0;
    uint16_t fit_bits[2] = {0};
    uint32_t fit_address = 0;
    for (auto& [uid, entry] : dict) {
        const ModeSAircraft* aircraft = std::get_if<ModeSAircraft>(&entry);
        if (aircraft == nullptr || (aircraft->icao_address & ~0xFFFFFFu) != 0) {
            continue;  // Only ICAO addresses answer interrogations.
        }
        uint32_t error_syndrome = packet.crc_syndrome ^ aircraft->icao_address;
        if (!ModeSBitErrors::MayBeOneOrTwoBitError(error_syndrome)) {
            continue;
        }
        uint16_t bits[2];
        uint16_t num_bits =
            ModeSBitErrors::Find(error_syndrome, len_bits, DecodedModeSPacket::kDFNumBits, best_num_bits, bits);
        if (num_bits == 0 || num_bits > best_num_bits) {
            continue;
        }
        RawModeSPacket corrected = packet.raw;
        for (uint16_t i = 0; i < num_bits; i++) {
            flip_bit(corrected.buffer, bits[i]);
        }
        DecodedModeSPacket corrected_packet(corrected);
        bool fits;
        bool airborne_state_known = true;
        bool is_airborne;
        if (has_altitude) {
            int32_t altitude_ft = AltitudeCodeToAltitudeFt(GetNBitsFromWordBuffer(13, 19, corrected.buffer));
            fits = aircraft->HasBitFlag(ModeSAircraft::kBitFlagBaroAltitudeValid) &&
                   altitude_ft > kAltitudeDecodeErrorInvalid &&
                   WithinStep(altitude_ft - aircraft->baro_altitude_ft, kCorrectionAltitudeStepFt,
                              kCorrectionClimbRateFtPerS, now_ms - aircraft->last_message_timestamp_ms);
            if (df == DecodedModeSPacket::kDownlinkFormatAltitudeReply ||
                df == DecodedModeSPacket::kDownlinkFormatCommBAltitudeReply) {
                ModeSAltitudeReplyPacket reply(corrected_packet);
                airborne_state_known = reply.airborne_state_known;
                is_airborne = reply.is_airborne;
            } else {
                is_airborne = GetNBitsFromWordBuffer(1, 5, corrected.buffer) == 0;  // Vertical status.
            }
        } else {
            ModeSIdentityReplyPacket reply(corrected_packet);
            fits = aircraft->squawk != ADSBTypes::kSquawkCodeNotYetReceived && reply.squawk == aircraft->squawk;
            airborne_state_known = reply.airborne_state_known;
            is_airborne = reply.is_airborne;
        }
        // The reply must not move the aircraft between the air and the ground.
        fits = fits &&
               (!airborne_state_known || is_airborne == aircraft->HasBitFlag(ModeSAircraft::kBitFlagIsAirborne));
        if (num_bits < best_num_bits) {
            best_num_bits = num_bits;  // A closer aircraft decides, whether it fits or not.
            num_fits = 0;
        }
        if (fits) {
            num_fits++;
            fit_address = aircraft->icao_address;
            fit_bits[0] = bits[0];
            fit_bits[1] = bits[1];
        }
    }
    if (best_num_bits > 2) {
        return false;  // No tracked aircraft within two bits.
    }
    if (num_fits != 1) {
        metrics_counter_.corrected_frames[kCorrectionRejected]++;
        return false;
    }
    // Flips in the address parity field look the same as an untracked aircraft with a nearby address, which keeps
    // replying with that address: stop correcting an address that repeats. The data bit flips are undone first, so
    // the address is the sender's even when its reply had another error.
    uint16_t first_parity_bit = len_bits - kAddressParityFieldNumBits;
    // Two flips in the parity field explain the reply no better than an untracked aircraft whose address is a few
    // bits away and whose reply had one bit error, so only one flip there may be made without data bit flips.
    if (best_num_bits == 2 && fit_bits[0] >= first_parity_bit && fit_bits[1] >= first_parity_bit) {
        metrics_counter_.corrected_frames[kCorrectionRejected]++;
        return false;
    }
    if (fit_bits[best_num_bits - 1] >= first_parity_bit) {
        uint32_t sender_address = packet.crc_syndrome;
        for (uint16_t i = 0; i < best_num_bits; i++) {
            if (fit_bits[i] < first_parity_bit) {
                sender_address ^= ModeSBitErrors::BitSyndrome(fit_bits[i], len_bits);
            }
        }
        if (RepeatsAsUncorrectedAddress(sender_address, now_ms)) {
            metrics_counter_.corrected_frames[kCorrectionRejected]++;
            return false;
        }
    }
    RawModeSPacket corrected = packet.raw;
    for (uint16_t i = 0; i < best_num_bits; i++) {
        flip_bit(corrected.buffer, fit_bits[i]);
    }
    packet = DecodedModeSPacket(corrected);
    if (packet.icao_address != fit_address) {
        return false;
    }
    packet.num_corrected_bits = best_num_bits;
    metrics_counter_.corrected_frames[best_num_bits == 1 ? kCorrectionAddressParity1Bit
                                                         : kCorrectionAddressParity2Bit]++;
    return true;
}

bool AircraftDictionary::RepeatsAsUncorrectedAddress(uint32_t address, uint32_t now_ms) {
    // Two way set associative, so two frequent addresses that share a set both keep their counts.
    uint32_t set = ModeSBitErrors::HashSlot(address, kRecentAddressSlotBits) & ~1u;
    RecentAddress* slot = nullptr;
    for (uint32_t i = set; i <= set + 1; i++) {
        RecentAddress& recent = recent_uncorrected_addresses_[i];
        bool live = (recent.address_and_count >> 24) != 0 && now_ms - recent.last_ms <= kRecentAddressWindowMs;
        if (live && (recent.address_and_count & 0xFFFFFF) == (address & 0xFFFFFF)) {
            slot = &recent;
            break;
        }
        if (slot == nullptr || !live || now_ms - recent.last_ms > now_ms - slot->last_ms) {
            slot = &recent;  // Replace an expired or the older entry.
        }
    }
    uint32_t count = (slot->address_and_count & 0xFFFFFF) == (address & 0xFFFFFF) &&
                             now_ms - slot->last_ms <= kRecentAddressWindowMs
                         ? slot->address_and_count >> 24
                         : 0;
    if (count < UINT8_MAX) {
        count++;
    }
    slot->address_and_count = (address & 0xFFFFFF) | count << 24;
    slot->last_ms = now_ms;
    return count >= kMaxUncorrectedAddressRepeats;
}

bool AircraftDictionary::IngestDecodedModeSPacket(DecodedModeSPacket& packet) {
    // Check validity and record stats.
    int16_t source = packet.raw.source;

    if (packet.is_valid && packet.num_corrected_bits > 0) {
        if (!AcceptCorrectedExtendedSquitter(packet)) {
            packet.is_valid = false;  // Not forwarded either.
            metrics_counter_.corrected_frames[kCorrectionRejected]++;
            return false;
        }
        metrics_counter_.corrected_frames[packet.num_corrected_bits == 1 ? kCorrectionExtendedSquitter1Bit
                                                                         : kCorrectionExtendedSquitter2Bit]++;
    } else if (config_.enable_address_parity_correction && packet.is_address_parity && !packet.is_valid &&
               !ContainsAircraft(packet.icao_address)) {
        // A corrected reply is forwarded but changes no aircraft: it fits an untracked aircraft a bit away, or a
        // reply with more bit errors, as well as the tracked one.
        if (CorrectAddressParityPacket(packet)) {
            packet.raw.flags |= RawModeSPacket::kFlagSkipAircraftDictionary;
        }
    }

    // Validate packet against ICAO addresses in dictionary, or allow it in if it's a DF=11 all call reply
    // packet tha validated itself (e.g. it's a response to a spontaneous acquisition squitter with interrogator
    // ID=0, making the checksum useable).
    if (packet.is_address_parity
#ifndef AIRCRAFT_DICTIONARY_TRUST_FORWARDED_ADDRESS_PARITY
        && ContainsAircraft(packet.icao_address)
#endif
    ) {
        // DF=0,4,5,16,20,21, or a DF=11 with a nonzero interrogator code.
        // Packet is address parity that is incapable of validating itself, and its CRC was
        // validated against the ICAO addresses in the aircraft dictionary.
        // When AIRCRAFT_DICTIONARY_TRUST_FORWARDED_ADDRESS_PARITY is set, the upstream validator
        // (RP2040) already confirmed this ICAO, so we skip the dictionary lookup.
        packet.is_valid = true;
    }

    switch (packet.raw.buffer_len_bytes) {
        case RawModeSPacket::kSquitterPacketLenBytes:

            if (!packet.is_valid) {
                return false;
            }

            // Record a valid squitter packet.
            metrics_counter_.valid_squitter_frames++;
            if (source >= 0 && source < kMaxNumSources) {
                metrics_counter_.valid_squitter_frames_by_source[source]++;
            }
            break;
        case RawModeSPacket::kExtendedSquitterPacketLenBytes:
            if (packet.is_valid) {
                metrics_counter_.valid_extended_squitter_frames++;
                if (source >= 0 && source < kMaxNumSources) {
                    metrics_counter_.valid_extended_squitter_frames_by_source[source]++;
                }
            } else {
#ifdef ON_ESP32
                // ESP32 should only be receiving valid packets.
                CONSOLE_ERROR("AircraftDictionary::IngestDecodedModeSPacket",
                              "Extended squitter packet failed checksum.");
#endif
                return false;  // Extended squitter frame failed CRC.
            }
            break;
        default:
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
            CONSOLE_ERROR(
                "AircraftDictionary::IngestDecodedModeSPacket",
                "Received packet with unrecognized byte length %d, expected %d (Squitter) or %d (Extended Squitter).",
                packet.raw.buffer_len_bytes, RawModeSPacket::kSquitterPacketLenBytes,
                RawModeSPacket::kExtendedSquitterPacketLenBytes);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
            return false;
    }

    // Forwarded, but no aircraft changes. Also set by the dictionary of the processor that forwarded it.
    if (packet.raw.flags & RawModeSPacket::kFlagSkipAircraftDictionary) {
        return true;
    }

    // Ingest packet.
    bool ingest_ret = false;
    uint16_t downlink_format = packet.downlink_format;
    switch (downlink_format) {
        // Altitude Reply Packet. DF=20 (Comm-B altitude reply) has the same FS, DR, UM and AC fields as DF=4.
        case DecodedModeSPacket::DownlinkFormat::kDownlinkFormatAltitudeReply:
        case DecodedModeSPacket::DownlinkFormat::kDownlinkFormatCommBAltitudeReply:
            ingest_ret = IngestModeSAltitudeReplyPacket(ModeSAltitudeReplyPacket(packet));
            break;
        // Identity Reply Packet. DF=21 (Comm-B identity reply) has the same FS, DR, UM and ID fields as DF=5.
        case DecodedModeSPacket::DownlinkFormat::kDownlinkFormatIdentityReply:
        case DecodedModeSPacket::DownlinkFormat::kDownlinkFormatCommBIdentityReply:
            ingest_ret = IngestModeSIdentityReplyPacket(ModeSIdentityReplyPacket(packet));
            break;
        // ACAS air-air surveillance replies carry vertical status and altitude.
        case DecodedModeSPacket::DownlinkFormat::kDownlinkFormatShortRangeAirToAirSurveillance:  // DF = 0
        case DecodedModeSPacket::DownlinkFormat::kDownlinkFormatLongRangeAirToAirSurveillance:   // DF = 16
            ingest_ret = IngestModeSAirAirSurveillancePacket(packet);
            break;
        case DecodedModeSPacket::DownlinkFormat::kDownlinkFormatAllCallReply:  // DF = 11
            ingest_ret = IngestModeSAllCallReplyPacket(ModeSAllCallReplyPacket(packet));
            break;
        // ADS-B Packets.
        case DecodedModeSPacket::DownlinkFormat::kDownlinkFormatExtendedSquitter:                // DF = 17
        case DecodedModeSPacket::DownlinkFormat::kDownlinkFormatExtendedSquitterNonTransponder:  // DF = 18
        case DecodedModeSPacket::DownlinkFormat::kDownlinkFormatMilitaryExtendedSquitter:        // DF = 19
            // Handle ADS-B Packets.
            ingest_ret = IngestModeSADSBPacket(ModeSADSBPacket(packet));
            break;
        case DecodedModeSPacket::DownlinkFormat::kDownlinkFormatCommDExtendedLengthMessage:  // DF = 24
            // Silently handle currently unsupported downlink formats.
            ingest_ret = true;
            break;

        default:
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
            CONSOLE_WARNING("AircraftDictionary::IngestDecodedModeSPacket",
                            "Encountered unexpected downlink format %d for ICAO 0x%lx.", downlink_format,
                            packet.icao_address);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
            ingest_ret = false;
    }
    return ingest_ret;
}

bool AircraftDictionary::IngestModeSIdentityReplyPacket(const ModeSIdentityReplyPacket& packet) {
    if (!packet.is_valid) {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("AircraftDictionary::IngestModeSIdentityReplyPacket", "Received invalid packet.");
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
        return false;
    }
    if (packet.downlink_format != ModeSIdentityReplyPacket::kDownlinkFormatIdentityReply &&
        packet.downlink_format != ModeSIdentityReplyPacket::kDownlinkFormatCommBIdentityReply) {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("AircraftDictionary::IngestModeSIdentityReplyPacket",
                        "Received Mode S packet with invalid downlink format %d, expected %d (Identity Reply).",
                        packet.downlink_format, ModeSIdentityReplyPacket::kDownlinkFormatIdentityReply);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
        return false;
    }

    uint32_t icao_address = packet.icao_address;
    uint32_t uid = Aircraft::ICAOToUID(icao_address, Aircraft::kAircraftTypeModeS);
    ModeSAircraft* aircraft_ptr = GetAircraftPtr<ModeSAircraft>(uid);
    if (aircraft_ptr == nullptr) {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("AircraftDictionary::IngestModeSIdentityReplyPacket",
                        "Unable to find or create new aircraft with ICAO address 0x%lx in dictionary.\r\n",
                        icao_address);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
        return false;  // unable to find or create new aircraft in dictionary
    }
    uint32_t timestamp_ms = get_time_since_boot_ms();
    if (packet.airborne_state_known) {
        aircraft_ptr->SetAirGroundFromModeS(packet.is_airborne, INT32_MIN, timestamp_ms);
    }
    aircraft_ptr->WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagAlert, packet.has_alert);
    aircraft_ptr->WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagIdent, packet.has_ident);
    aircraft_ptr->squawk = packet.squawk;
    aircraft_ptr->last_message_timestamp_ms = timestamp_ms;
    aircraft_ptr->IncrementNumFramesReceived(packet.raw.buffer_len_bytes ==
                                             RawModeSPacket::kExtendedSquitterPacketLenBytes);

    return true;
}

bool AircraftDictionary::IngestModeSAltitudeReplyPacket(const ModeSAltitudeReplyPacket& packet) {
    if (!packet.is_valid) {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("AircraftDictionary::IngestModeSAltitudeReplyPacket", "Received invalid packet.");
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
        return false;
    }
    if (packet.downlink_format != ModeSAltitudeReplyPacket::kDownlinkFormatAltitudeReply &&
        packet.downlink_format != ModeSAltitudeReplyPacket::kDownlinkFormatCommBAltitudeReply) {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("AircraftDictionary::IngestModeSAltitudeReplyPacket",
                        "Received Mode S packet with invalid downlink format %d, expected %d (Altitude Reply).",
                        packet.downlink_format, ModeSAltitudeReplyPacket::kDownlinkFormatAltitudeReply);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
        return false;
    }

    uint32_t icao_address = packet.icao_address;
    uint32_t uid = Aircraft::ICAOToUID(icao_address, Aircraft::kAircraftTypeModeS);
    ModeSAircraft* aircraft_ptr = GetAircraftPtr<ModeSAircraft>(uid);
    if (aircraft_ptr == nullptr) {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("AircraftDictionary::IngestModeSAltitudeReplyPacket",
                        "Unable to find or create new aircraft with ICAO address 0x%lx in dictionary.\r\n",
                        icao_address);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
        return false;  // unable to find or create new aircraft in dictionary
    }
    uint32_t timestamp_ms = get_time_since_boot_ms();
    if (packet.airborne_state_known) {
        aircraft_ptr->SetAirGroundFromModeS(
            packet.is_airborne, packet.altitude_ft > kAltitudeDecodeErrorInvalid ? packet.altitude_ft : INT32_MIN,
            timestamp_ms);
    }
    aircraft_ptr->WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagAlert, packet.has_alert);
    aircraft_ptr->WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagIdent, packet.has_ident);
    aircraft_ptr->SetBaroAltitude(packet.altitude_ft);
    aircraft_ptr->last_message_timestamp_ms = timestamp_ms;
    aircraft_ptr->IncrementNumFramesReceived(packet.raw.buffer_len_bytes ==
                                             RawModeSPacket::kExtendedSquitterPacketLenBytes);

    return true;
}

bool AircraftDictionary::IngestModeSAirAirSurveillancePacket(const DecodedModeSPacket& packet) {
    if (!packet.is_valid) {
        return false;
    }
    if (packet.downlink_format != DecodedModeSPacket::kDownlinkFormatShortRangeAirToAirSurveillance &&
        packet.downlink_format != DecodedModeSPacket::kDownlinkFormatLongRangeAirToAirSurveillance) {
        return false;
    }

    uint32_t uid = Aircraft::ICAOToUID(packet.icao_address, Aircraft::kAircraftTypeModeS);
    ModeSAircraft* aircraft_ptr = GetAircraftPtr<ModeSAircraft>(uid);
    if (aircraft_ptr == nullptr) {
        return false;  // unable to find or create new aircraft in dictionary
    }
    uint32_t timestamp_ms = get_time_since_boot_ms();
    // Bits 20-32 - Altitude Code (AC), same encoding as DF=4.
    int32_t altitude_ft = AltitudeCodeToAltitudeFt(GetNBitsFromWordBuffer(13, 19, packet.raw.buffer));
    // Bit 6 - Vertical Status (VS): 0 = airborne, 1 = on the ground.
    aircraft_ptr->SetAirGroundFromModeS(GetNBitsFromWordBuffer(1, 5, packet.raw.buffer) == 0,
                                        altitude_ft > kAltitudeDecodeErrorInvalid ? altitude_ft : INT32_MIN,
                                        timestamp_ms);
    aircraft_ptr->SetBaroAltitude(altitude_ft);
    aircraft_ptr->last_message_timestamp_ms = timestamp_ms;
    aircraft_ptr->IncrementNumFramesReceived(packet.raw.buffer_len_bytes ==
                                             RawModeSPacket::kExtendedSquitterPacketLenBytes);

    return true;
}

bool AircraftDictionary::IngestModeSAllCallReplyPacket(const ModeSAllCallReplyPacket& packet) {
    if (!packet.is_valid) {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("AircraftDictionary::IngestModeSAllCallReplyPacket", "Received invalid packet.");
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
        return false;
    }
    if (packet.downlink_format != DecodedModeSPacket::kDownlinkFormatAllCallReply) {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("AircraftDictionary::IngestModeSAllCallReplyPacket",
                        "Received Mode S packet with invalid downlink format %d, expected %d (All Call Reply).",
                        packet.downlink_format, DecodedModeSPacket::kDownlinkFormatAllCallReply);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
        return false;
    }

    // Populate the dictionary with the aircraft, or look it up if the ICAO doesn't yet exist.
    uint32_t icao_address = packet.icao_address;
    uint32_t uid = Aircraft::ICAOToUID(icao_address, Aircraft::kAircraftTypeModeS);
    ModeSAircraft* aircraft_ptr = GetAircraftPtr<ModeSAircraft>(uid);
    if (aircraft_ptr == nullptr) {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("AircraftDictionary::IngestModeSAllCallReplyPacket",
                        "Unable to find or create new aircraft with ICAO address 0x%lx in dictionary.\r\n",
                        icao_address);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
        return false;  // unable to find or create new aircraft in dictionary
    }
    uint32_t timestamp_ms = get_time_since_boot_ms();
    aircraft_ptr->last_message_timestamp_ms = timestamp_ms;

    // Update aircaft transponder capability.
    aircraft_ptr->transponder_capability = packet.capability;
    // CA = 4 and 5 say on the ground or airborne; 0, 6 and 7 don't say.
    if (packet.capability == DecodedModeSPacket::kCALevel2PlusTransponderOnSurfaceCanSetCA7 ||
        packet.capability == DecodedModeSPacket::kCALevel2PlusTransponderAirborneCanSetCA7) {
        aircraft_ptr->SetAirGroundFromModeS(
            packet.capability == DecodedModeSPacket::kCALevel2PlusTransponderAirborneCanSetCA7, INT32_MIN, timestamp_ms);
    }

    return true;
}

bool AircraftDictionary::IngestModeSADSBPacket(const ModeSADSBPacket& packet) {
    if (!packet.is_valid) {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("AircraftDictionary::IngestModeSADSBPacket", "Received invalid packet.");
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
        return false;
    }
    // We can accept DF=17 (Extended Squitter) and DF=18 (Extended Squitter Non-Transponder). Will need to check Code
    // Format field for DF=18 to make sure we can accept it.
    switch (packet.downlink_format) {
        case ModeSADSBPacket::kDownlinkFormatExtendedSquitter:  // DF = 17
            // Valid DF=17 packet.
            break;
        case ModeSADSBPacket::kDownlinkFormatExtendedSquitterNonTransponder:  // DF = 18
            // Only accept DF=18 packets with Code Format = 0, 1, 2, 5, 6.
            // DO-260C Table 2-7.
            switch (packet.ca_cf.code_format) {
                case 0:  // AA field holds the transmitting ADS-B Participant's 24-bit ICAO address.
                case 1:  // AA field holds an anonymous 24-bit address, ground vehicle address, or surface obstruction
                         // address.
                case 2:  // Fine TIS-B Message using ICAO 24-bit address.
                case 5:  // Fine TIS-B Message using non-ICAO 24-bit address.
                case 6:  // ADS-R, rebroadcast of ADSB from alternate data link, and ADS-SLR, rebroadcast of ADSB on
                         // same data link, using same type code and message format as DF17 except for bits modified in
                         // DO-260C section 2.2.18.
                    break;  // Valid Code Format for DF=18 packet.
                default:
                    // 3 Reserved.
                    // 7 Reserved.
                    // 4 Traffic Uplink Management Messages.
                    return true;  // Unsupported Code Format for DF=18 packet.
            }
            break;
        case ModeSADSBPacket::kDownlinkFormatMilitaryExtendedSquitter:  // DF = 19
            // Accept military packets but bail out after recording the ICAO.
            break;
        default:
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
            CONSOLE_WARNING("AircraftDictionary::IngestModeSADSBPacket",
                            "Received Mode S packet with invalid downlink format %d, expected %d (Extended Squitter).",
                            packet.downlink_format, ModeSADSBPacket::kDownlinkFormatExtendedSquitter);
#endif                     // ADSB_VERBOSE_PACKET_WARNINGS
            return false;  // Only allow valid DF17, DF18 packets.
    }

    uint32_t icao_address = packet.icao_address;
    ModeSAircraft::AddressType address_type = ModeSAircraft::GetAddressType(packet);
    if (address_type == ModeSAircraft::kAddressTypeInvalid) {
        return true;  // DF18 message that doesn't describe a target.
    }
    uint32_t uid = ModeSAircraft::AddressToUID(icao_address, address_type);
    // Identification messages have no ICAO/Mode A flag. A TIS-B or ADS-R one goes to the non-ICAO entry with its
    // address if there is no ICAO entry, so that it doesn't start a target of its own.
    bool is_identification = packet.type_code >= ModeSADSBPacket::kTypeCodeAircraftID &&
                             packet.type_code < ModeSADSBPacket::kTypeCodeSurfacePosition;
    if (is_identification &&
        (address_type == ModeSAircraft::kAddressTypeTISBICAO || address_type == ModeSAircraft::kAddressTypeADSRICAO) &&
        !ContainsAircraft(uid)) {
        ModeSAircraft::AddressType other_type = address_type == ModeSAircraft::kAddressTypeTISBICAO
                                                    ? ModeSAircraft::kAddressTypeTISBTrackFile
                                                    : ModeSAircraft::kAddressTypeADSROther;
        uint32_t other_uid = ModeSAircraft::AddressToUID(icao_address, other_type);
        if (ContainsAircraft(other_uid)) {
            address_type = other_type;
            uid = other_uid;
        }
    }
    ModeSAircraft* aircraft_ptr = GetAircraftPtr<ModeSAircraft>(uid);
    if (aircraft_ptr == nullptr) {
        // This should never happen, since the aircraft dictionary will automatically remove the oldest aircraft to make
        // space for a new one if full.
        CONSOLE_ERROR("AircraftDictionary::IngestModeSADSBPacket",
                      "Unable to find or create new aircraft with ICAO address 0x%lx in dictionary.\r\n", icao_address);
        return false;  // unable to find or create new aircraft in dictionary
    }
    uint32_t timestamp_ms = get_time_since_boot_ms();
    aircraft_ptr->last_message_timestamp_ms = timestamp_ms;

    if (packet.downlink_format == ModeSADSBPacket::kDownlinkFormatMilitaryExtendedSquitter) {
        // Don't attempt to decode military extended squitter packets, since we don't have the specs for them. Just mark
        // the aircraft as military and record the ICAO and signal strength / quality.
        aircraft_ptr->RecordSignalStrength(packet.raw);
        aircraft_ptr->last_message_signal_quality_db = packet.raw.sigq_db;
        aircraft_ptr->WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagIsMilitary, true);
        return true;  // Early bail out.
    }
    if (!aircraft_ptr->AcceptAddressType(address_type, packet.type_code, timestamp_ms)) {
        aircraft_ptr->IncrementNumFramesReceived(true);
        return true;  // A more direct source holds this data.
    }
    // Signal strength of the transmitter that is reported.
    aircraft_ptr->RecordSignalStrength(packet.raw);
    aircraft_ptr->last_message_signal_quality_db = packet.raw.sigq_db;

    bool ret = false;
    uint16_t type_code = packet.type_code;
    PositionSnapshot position_before = PositionSnapshot::Of(*aircraft_ptr);
    switch (type_code) {
        case ModeSADSBPacket::kTypeCodeNoPosition:  // TC = 0 (No Position Information)
            ret = aircraft_ptr->ApplyNoPositionMessage(packet);
            UpdateDistanceAndBearingIfMoved(*aircraft_ptr, position_before);
            break;
        case ModeSADSBPacket::kTypeCodeAircraftID:      // TC = 1 (Aircraft Identification)
        case ModeSADSBPacket::kTypeCodeAircraftID + 1:  // TC = 2 (Aircraft Identification)
        case ModeSADSBPacket::kTypeCodeAircraftID + 2:  // TC = 3 (Aircraft Identification)
        case ModeSADSBPacket::kTypeCodeAircraftID + 3:  // TC = 4 (Aircraft Identification)
            ret = aircraft_ptr->ApplyAircraftIDMessage(packet);
            break;
        case ModeSADSBPacket::kTypeCodeSurfacePosition:      // TC = 5 (Surface Position)
        case ModeSADSBPacket::kTypeCodeSurfacePosition + 1:  // TC = 6 (Surface Position)
        case ModeSADSBPacket::kTypeCodeSurfacePosition + 2:  // TC = 7 (Surface Position)
        case ModeSADSBPacket::kTypeCodeSurfacePosition + 3:  // TC = 8 (Surface Position)
            ret = aircraft_ptr->ApplySurfacePositionMessage(
                packet, distance_reference_.lat_awb, distance_reference_.lon_awb, config_.enable_cpr_position_filter,
                reference_position_valid_);
            UpdateDistanceAndBearingIfMoved(*aircraft_ptr, position_before);
            break;
        case ModeSADSBPacket::kTypeCodeAirbornePositionBaroAlt:      // TC = 9 (Airborne Position w/ Baro Altitude)
        case ModeSADSBPacket::kTypeCodeAirbornePositionBaroAlt + 1:  // TC = 10 (Airborne Position w/ Baro Altitude)
        case ModeSADSBPacket::kTypeCodeAirbornePositionBaroAlt + 2:  // TC = 11 (Airborne Position w/ Baro Altitude)
        case ModeSADSBPacket::kTypeCodeAirbornePositionBaroAlt + 3:  // TC = 12 (Airborne Position w/ Baro Altitude)
        case ModeSADSBPacket::kTypeCodeAirbornePositionBaroAlt + 4:  // TC = 13 (Airborne Position w/ Baro Altitude)
        case ModeSADSBPacket::kTypeCodeAirbornePositionBaroAlt + 5:  // TC = 14 (Airborne Position w/ Baro Altitude)
        case ModeSADSBPacket::kTypeCodeAirbornePositionBaroAlt + 6:  // TC = 15 (Airborne Position w/ Baro Altitude)
        case ModeSADSBPacket::kTypeCodeAirbornePositionBaroAlt + 7:  // TC = 16 (Airborne Position w/ Baro Altitude)
        case ModeSADSBPacket::kTypeCodeAirbornePositionBaroAlt + 8:  // TC = 17 (Airborne Position w/ Baro Altitude)
        case ModeSADSBPacket::kTypeCodeAirbornePositionBaroAlt + 9:  // TC = 18 (Airborne Position w/ Baro Altitude)
        case ModeSADSBPacket::kTypeCodeAirbornePositionGNSSAlt:      // TC = 20 (Airborne Position w/ GNSS Altitude)
        case ModeSADSBPacket::kTypeCodeAirbornePositionGNSSAlt + 1:  // TC = 21 (Airborne Position w/ GNSS Altitude)
        case ModeSADSBPacket::kTypeCodeAirbornePositionGNSSAlt + 2:  // TC = 22 (Airborne Position w/ GNSS Altitude)
            ret = aircraft_ptr->ApplyAirbornePositionMessage(packet, config_.enable_cpr_position_filter);
            UpdateDistanceAndBearingIfMoved(*aircraft_ptr, position_before);
            break;
        case ModeSADSBPacket::kTypeCodeAirborneVelocities:  // TC = 19 (Airborne Velocities)
            ret = aircraft_ptr->ApplyAirborneVelocitiesMessage(packet);
            break;
        case ModeSADSBPacket::kTypeCodeReserved:      // TC = 23 (Reserved)
        case ModeSADSBPacket::kTypeCodeReserved + 1:  // TC = 24 (Reserved)
        case ModeSADSBPacket::kTypeCodeReserved + 2:  // TC = 25 (Reserved)
        case ModeSADSBPacket::kTypeCodeReserved + 3:  // TC = 26 (Reserved)
        case ModeSADSBPacket::kTypeCodeReserved + 4:  // TC = 27 (Reserved)
            ret = true;                               // Silently ignore reserved messages.
            break;
        case ModeSADSBPacket::kTypeCodeAircraftStatus:  // TC = 28 (Aircraft Status)
            ret = aircraft_ptr->ApplyAircraftStatusMessage(packet);
            break;
        case ModeSADSBPacket::kTypeCodeTargetStateAndStatusInfo:  // TC = 29 (Target state and status info)
            ret = aircraft_ptr->ApplyTargetStateAndStatusInfoMessage(packet);
            break;
        case ModeSADSBPacket::kTypeCodeAircraftOperationStatus:  // TC = 31 (Aircraft operation status)
            ret = aircraft_ptr->ApplyAircraftOperationStatusMessage(packet);
            break;
        default:
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
            CONSOLE_WARNING("AircraftDictionary::IngestModeSADSBPacket",
                            "Received ADSB message with unsupported type code %d for ICAO 0x%lx.", type_code,
                            packet.icao_address);
#endif                   // ADSB_VERBOSE_PACKET_WARNINGS
            ret = true;  // TC = 30 (Reserved): silently ignore.
    }
    ModeSAircraft::AddressType reported_type = aircraft_ptr->GetAddressType();
    aircraft_ptr->WriteBitFlag(
        ModeSAircraft::BitFlag::kBitFlagIsNonTransponder,
        reported_type != ModeSAircraft::kAddressTypeADSBICAO && reported_type != ModeSAircraft::kAddressTypeModeS);
    if (ret) {
        aircraft_ptr->IncrementNumFramesReceived(true);  // Count the received Mode S frame.
    } else {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("AircraftDictionary::IngestModeSADSBPacket",
                        "Failed to apply ADSB message with type code %d to ICAO 0x%lx.", type_code,
                        packet.icao_address);
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
    }
    return ret;
}

bool AircraftDictionary::IngestDecodedUATADSBPacket(const DecodedUATADSBPacket& packet) {
    // Check validity. We don't record stats since those are pulled from the Sub GHz radio device status directly.
    if (!packet.is_valid) {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("AircraftDictionary::IngestDecodedUATADSBPacket", "Received invalid packet.");
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
        return false;
    }

    UATAircraft* aircraft_ptr =
        GetAircraftPtr<UATAircraft>(Aircraft::ICAOToUID(packet.GetICAOAddress(), Aircraft::kAircraftTypeUAT));
    if (aircraft_ptr == nullptr) {
#ifdef ADSB_VERBOSE_PACKET_WARNINGS
        CONSOLE_WARNING("AircraftDictionary::IngestDecodedUATADSBPacket",
                        "Unable to find or create new UAT aircraft with ICAO address 0x%lx in dictionary.\r\n",
                        packet.GetICAOAddress());
#endif  // ADSB_VERBOSE_PACKET_WARNINGS
        return false;  // unable to find or create new aircraft in dictionary
    }
    aircraft_ptr->last_message_timestamp_ms = get_time_since_boot_ms();
    aircraft_ptr->last_message_signal_strength_dbm = packet.raw.sigs_dbm;
    aircraft_ptr->last_message_signal_quality_bits = packet.raw.sigq_bits;

    // Apply the packet header.

    bool ingest_ret = true;
    if (packet.has_state_vector) {
        // Apply UAT state vector to aircraft.
        PositionSnapshot position_before = PositionSnapshot::Of(*aircraft_ptr);
        ingest_ret &= aircraft_ptr->ApplyUATADSBStateVector(packet.state_vector);
        UpdateDistanceAndBearingIfMoved(*aircraft_ptr, position_before);

        switch (aircraft_ptr->GetAddressQualifier()) {
            case UATAircraft::kTISBTargetWithICAO24BitAddress:
            case UATAircraft::kTISBTargetWithTrackFileIdentifier:
                // TIS-B target. Extract TIS-B station information.
                aircraft_ptr->tis_b_site_id = (packet.state_vector.utc_coupled_or_tis_b_site_id & 0b1111);
                break;
            default:
                // ADS-B target. Has bit indicating UTC coupled condition.
                aircraft_ptr->utc_coupled = ((packet.state_vector.utc_coupled_or_tis_b_site_id >> 3) & 0b1) != 0;
        }
    }
    if (packet.has_mode_status) {
        // Apply UAT mode status to aircraft.
        ingest_ret &= aircraft_ptr->ApplyUATADSBModeStatus(packet.mode_status);
    }
    if (packet.has_auxiliary_state_vector) {
        // Apply UAT auxiliary state vector to aircraft.
        ingest_ret &=
            aircraft_ptr->ApplyUATADSBAuxiliaryStateVector(packet.state_vector, packet.auxiliary_state_vector);
    }
    if (packet.has_target_state) {
        // Apply UAT target state to aircraft.
        ingest_ret &= aircraft_ptr->ApplyUATADSBTargetState(packet.target_state);
    }
    if (packet.has_trajectory_change) {
        // Apply UAT trajectory change to aircraft.
        ingest_ret &= aircraft_ptr->ApplyUATADSBTrajectoryChange(packet.trajectory_change);
    }

    if (ingest_ret) {
        aircraft_ptr->IncrementNumFramesReceived();
    }
    return ingest_ret;
}

uint32_t RemoteIDAircraft::MACToAddress(const uint8_t mac[6]) {
    // Derive a stable 24-bit dictionary address from the transmitter MAC. The top nibble (address qualifier) is left 0.
    return crc24(mac, 6) & 0x00FFFFFFu;
}

namespace {
// Location and System (operator) positions as sent, in 1e-7 degrees: the Open Drone ID decoder only gives doubles.
struct RemoteIDLatLonE7 {
    int32_t lat = 0, lon = 0;
    int32_t operator_lat = 0, operator_lon = 0;

    // Reads one 25-byte message; later messages of a type override earlier ones, as in the decoder.
    void Read(const uint8_t* message) {
        if (decodeMessageType(message[0]) == ODID_MESSAGETYPE_LOCATION) {
            const auto* loc = reinterpret_cast<const ODID_Location_encoded*>(message);
            lat = loc->Latitude;
            lon = loc->Longitude;
        } else if (decodeMessageType(message[0]) == ODID_MESSAGETYPE_SYSTEM) {
            const auto* sys = reinterpret_cast<const ODID_System_encoded*>(message);
            operator_lat = sys->OperatorLatitude;
            operator_lon = sys->OperatorLongitude;
        }
    }
};
}  // namespace

bool AircraftDictionary::IngestRawRemoteIDPacket(const RawRemoteIDPacket& packet) {
    metrics_counter_.raw_remote_id_frames++;

    if (packet.payload_len_bytes == 0 || packet.payload_len_bytes > RawRemoteIDPacket::kMaxPayloadLenBytes) {
        return false;
    }

    // Decode the Open Drone ID payload. ODID_UAS_Data is large (~900B) but transient; it lives on the stack only for the
    // duration of this call. Both the ESP32 (16 KB main task) and RP2040 main loop have ample stack for it.
    ODID_UAS_Data uas_data;
    odid_initUasData(&uas_data);
    RemoteIDLatLonE7 lat_lon;
    if (packet.GetIsMessagePack()) {
        const auto* pack = reinterpret_cast<const ODID_MessagePack_encoded*>(packet.payload);
        if (decodeMessagePack(&uas_data, pack) != ODID_SUCCESS) {
            return false;
        }
        for (int i = 0; i < pack->MsgPackSize; i++) {
            lat_lon.Read(pack->Messages[i].rawData);
        }
    } else {
        // A single 25-byte Open Drone ID message. decodeOpenDroneID populates the matching field + valid flag.
        if (decodeOpenDroneID(&uas_data, packet.payload) == ODID_MESSAGETYPE_INVALID) {
            return false;
        }
        lat_lon.Read(packet.payload);
    }

    uint32_t address = RemoteIDAircraft::MACToAddress(packet.source_mac);
    RemoteIDAircraft* aircraft =
        GetAircraftPtr<RemoteIDAircraft>(Aircraft::ICAOToUID(address, Aircraft::kAircraftTypeRemoteID));
    if (aircraft == nullptr) {
        CONSOLE_WARNING("AircraftDictionary::IngestRawRemoteIDPacket",
                        "Unable to find or create Remote ID aircraft for address 0x%06lx.", address);
        return false;
    }

    aircraft->last_message_timestamp_ms = get_time_since_boot_ms();
    aircraft->last_message_signal_strength_dbm = packet.rssi_dbm;
    aircraft->transport = packet.transport;
    memcpy(aircraft->source_mac, packet.source_mac, sizeof(aircraft->source_mac));

    // Basic ID: UAS serial / registration + aircraft category.
    if (uas_data.BasicIDValid[0]) {
        memcpy(aircraft->uas_id, uas_data.BasicID[0].UASID, RemoteIDAircraft::kIDLenChars);
        aircraft->uas_id[RemoteIDAircraft::kIDLenChars] = '\0';
        aircraft->uas_id_type = static_cast<uint8_t>(uas_data.BasicID[0].IDType);
        aircraft->ua_type = static_cast<uint8_t>(uas_data.BasicID[0].UAType);
        aircraft->WriteBitFlag(RemoteIDAircraft::kBitFlagBasicIDValid, true);
    }

    // Location / Vector: UA position, altitude, track, speed.
    PositionSnapshot position_before = PositionSnapshot::Of(*aircraft);
    if (uas_data.LocationValid) {
        const ODID_Location_data& loc = uas_data.Location;
        aircraft->operational_status = static_cast<uint8_t>(loc.Status);
        aircraft->WriteBitFlag(RemoteIDAircraft::kBitFlagIsAirborne, loc.Status == ODID_STATUS_AIRBORNE);

        // Position: ODID uses 0 deg for "invalid / no value". A real UA at exactly (0, 0) is not a realistic case.
        if (lat_lon.lat != 0 || lat_lon.lon != 0) {
            aircraft->latitude_awb = DegE7ToAWB(lat_lon.lat);
            aircraft->longitude_awb = DegE7ToAWB(lat_lon.lon);
            aircraft->last_position_update_ms = aircraft->last_message_timestamp_ms;
            aircraft->WriteBitFlag(RemoteIDAircraft::kBitFlagPositionValid, true);
        }
        if (loc.Direction != INV_DIR && loc.Direction >= 0.0f && loc.Direction < 360.0f) {
            aircraft->direction_deg = loc.Direction;
            aircraft->WriteBitFlag(RemoteIDAircraft::kBitFlagDirectionValid, true);
        }
        if (loc.SpeedHorizontal != INV_SPEED_H) {
            aircraft->speed_kts = MpsToKts(static_cast<int>(loc.SpeedHorizontal));
            aircraft->last_velocity_update_ms = aircraft->last_message_timestamp_ms;
            aircraft->WriteBitFlag(RemoteIDAircraft::kBitFlagHorizontalSpeedValid, true);
        }
        if (loc.SpeedVertical != INV_SPEED_V) {
            aircraft->gnss_vertical_rate_fpm = MetersToFeet(static_cast<int>(loc.SpeedVertical)) * 60;
            aircraft->WriteBitFlag(RemoteIDAircraft::kBitFlagVerticalRateValid, true);
        }
        if (loc.AltitudeGeo != INV_ALT) {
            aircraft->gnss_altitude_ft = MetersToFeet(static_cast<int>(loc.AltitudeGeo));
            aircraft->WriteBitFlag(RemoteIDAircraft::kBitFlagGNSSAltitudeValid, true);
        }
        if (loc.AltitudeBaro != INV_ALT) {
            aircraft->baro_altitude_ft = MetersToFeet(static_cast<int>(loc.AltitudeBaro));
        }
        if (loc.Height != INV_ALT) {
            aircraft->height_above_takeoff_ft = MetersToFeet(static_cast<int>(loc.Height));
            aircraft->height_type = static_cast<uint8_t>(loc.HeightType);
            aircraft->WriteBitFlag(RemoteIDAircraft::kBitFlagHeightValid, true);
        }
    }
    bool position_message = kSwarmRecording && uas_data.LocationValid && (lat_lon.lat != 0 || lat_lon.lon != 0);
    UpdateDistanceAndBearingIfMoved(*aircraft, position_before, position_message);

    // System: operator (pilot) location + operator geometric altitude.
    if (uas_data.SystemValid) {
        const ODID_System_data& sys = uas_data.System;
        if (lat_lon.operator_lat != 0 || lat_lon.operator_lon != 0) {
            aircraft->operator_latitude_awb = DegE7ToAWB(lat_lon.operator_lat);
            aircraft->operator_longitude_awb = DegE7ToAWB(lat_lon.operator_lon);
            aircraft->WriteBitFlag(RemoteIDAircraft::kBitFlagOperatorPositionValid, true);
        }
        if (sys.OperatorAltitudeGeo != INV_ALT) {
            aircraft->operator_altitude_geo_ft = MetersToFeet(static_cast<int>(sys.OperatorAltitudeGeo));
        }
    }

    // Operator ID: operator registration string.
    if (uas_data.OperatorIDValid) {
        memcpy(aircraft->operator_id, uas_data.OperatorID.OperatorId, RemoteIDAircraft::kIDLenChars);
        aircraft->operator_id[RemoteIDAircraft::kIDLenChars] = '\0';
        aircraft->WriteBitFlag(RemoteIDAircraft::kBitFlagOperatorIDValid, true);
    }

    metrics_counter_.valid_remote_id_frames++;
    aircraft->IncrementNumFramesReceived();
    return true;
}

bool AircraftDictionary::RemoveAircraft(uint32_t uid) {
    auto itr = dict.find(uid);
    if (itr != dict.end()) {
        dict.erase(itr);
        return true;
    }
    CONSOLE_WARNING("AircraftDictionary::RemoveAircraft",
                    "Attempted to remove aircraft with UID 0x%lx, but it was not found in the dictionary.", uid);
    return false;  // aircraft was not found in the dictionary
}

bool AircraftDictionary::RemoveTestContact() {
    if (!may_hold_test_contacts_) return false;
    for (auto it = dict.begin(); it != dict.end(); ++it) {
        if (IsTestContact(it->second)) {
            dict.erase(it);
            return true;
        }
    }
    may_hold_test_contacts_ = false;
    return false;
}

bool AircraftDictionary::RemoveOldestAircraft() {
    if (RemoveTestContact()) return true;  // Real aircraft keep their places.
    if (dict.empty()) {
        return false;
    }
    auto oldest_it = dict.begin();
    uint32_t oldest_timestamp = std::visit(
        [](Aircraft& aircraft) -> uint32_t { return aircraft.last_message_timestamp_ms; }, oldest_it->second);
    for (auto it = std::next(oldest_it); it != dict.end(); ++it) {
        uint32_t ts =
            std::visit([](Aircraft& aircraft) -> uint32_t { return aircraft.last_message_timestamp_ms; }, it->second);
        if (ts < oldest_timestamp) {
            oldest_timestamp = ts;
            oldest_it = it;
        }
    }
    if (lowest_aircraft_entry == &oldest_it->second) {
        lowest_aircraft_entry = nullptr;
    }
    dict.erase(oldest_it);
    return true;
}

void AircraftDictionary::SetReferencePosition(uint32_t latitude_awb, uint32_t longitude_awb) {
    // Any move makes the next Update() recompute every aircraft's distance and bearing.
    if (!reference_position_valid_ || latitude_awb != distance_reference_.lat_awb ||
        longitude_awb != distance_reference_.lon_awb) {
        distance_reference_.Set(latitude_awb, longitude_awb);
        BumpReferenceEpoch();
    }
    reference_position_valid_ = true;
}

void AircraftDictionary::BumpReferenceEpoch() {
    reference_epoch_++;
    if (reference_epoch_ == kDistanceEpochStale) {
        reference_epoch_ = 0;
    }
}

void AircraftDictionary::ClearReferencePosition() {
    if (reference_position_valid_) {
        BumpReferenceEpoch();
    }
    reference_position_valid_ = false;
    reference_altitude_valid_ = false;
}

void AircraftDictionary::UpdateDistanceAndBearing(Aircraft &aircraft, bool position_valid) {
    aircraft.distance_reference_epoch = reference_epoch_;
    if (!position_valid || !reference_position_valid_) {
        aircraft.distance_m = Aircraft::kDistanceUnknown;
        return;
    }
    CalculateDistanceAndBearing(distance_reference_, aircraft.latitude_awb, aircraft.longitude_awb, aircraft.distance_m,
                                aircraft.bearing_bam16);
}

bool ModeSAircraft::SetCPRLatLon(uint32_t n_lat_cpr, uint32_t n_lon_cpr, bool odd, uint32_t received_timestamp_ms) {
    if (n_lat_cpr > kCPRLatLonMaxCount || n_lon_cpr > kCPRLatLonMaxCount) {
        CONSOLE_ERROR("ModeSAircraft::SetCPRLatLon",
                      "Received CPR packet with out of bounds lat/lon values (%lu, %lu).", n_lat_cpr, n_lon_cpr);
        return false;  // counts out of bounds, don't parse
    }
    CPRPacket& complementary_packet = odd ? last_even_packet_ : last_odd_packet_;
    uint32_t received_timestamp_delta_ms = received_timestamp_ms > complementary_packet.received_timestamp_ms
                                               ? received_timestamp_ms - complementary_packet.received_timestamp_ms
                                               : complementary_packet.received_timestamp_ms - received_timestamp_ms;
    if (received_timestamp_delta_ms > GetMaxAllowedCPRIntervalMs(received_timestamp_ms)) {
        // Clear out old packet to avoid an invalid decode from packets that are too far apart in time.
        ClearCPRPackets();
    }

    CPRPacket& packet = odd ? last_odd_packet_ : last_even_packet_;
    // NOTE: Packet received timestamps are from the MLAT timer.
    packet.received_timestamp_ms = received_timestamp_ms;
    packet.n_lat = n_lat_cpr;
    packet.n_lon = n_lon_cpr;
    return true;
}

/**
 * Private functions and associated helpers.
 */

void ADSLAircraft::ApplyTraffic(const DecodedADSLPacket& packet) {
    const DecodedADSLPacket::Traffic& t = packet.traffic;
    category = t.category;
    flight_state = t.flight_state;
    emergency = t.emergency;
    navigation_integrity = t.navigation_integrity;
    horizontal_accuracy = t.horizontal_accuracy;
    vertical_accuracy = t.vertical_accuracy;
    velocity_accuracy = t.velocity_accuracy;
    source_integrity_level = t.source_integrity_level;
    design_assurance = t.design_assurance;
    WriteBitFlag(kBitFlagRelayed, packet.relayed);
    WriteBitFlag(kBitFlagIsAirborne, t.flight_state == DecodedADSLPacket::kFlightStateAirborne);

    uint32_t now_ms = get_time_since_boot_ms();
    if (t.position_valid) {
        latitude_awb = t.latitude_awb;
        longitude_awb = t.longitude_awb;
        last_position_update_ms = now_ms;
    }
    WriteBitFlag(kBitFlagPositionValid, t.position_valid);
    if (t.altitude_valid) gnss_altitude_ft = MetersToFeet(t.altitude_wgs84_m);
    WriteBitFlag(kBitFlagGNSSAltitudeValid, t.altitude_valid);
    if (t.ground_speed_valid) {
        speed_kts = static_cast<int32_t>(t.ground_speed_mps * 3600.0f / kMetersPerNauticalMile + 0.5f);
        last_velocity_update_ms = now_ms;
    }
    WriteBitFlag(kBitFlagHorizontalSpeedValid, t.ground_speed_valid);
    if (t.track_valid) direction_deg = t.track_deg;
    WriteBitFlag(kBitFlagDirectionValid, t.track_valid);
    if (t.vertical_rate_valid) {
        float fpm = t.vertical_rate_mps * 60.0f * 3.28084f;
        gnss_vertical_rate_fpm = static_cast<int32_t>(fpm < 0 ? fpm - 0.5f : fpm + 0.5f);
    }
    WriteBitFlag(kBitFlagGNSSVerticalRateValid, t.vertical_rate_valid);
}

ADSBTypes::EmitterCategory ADSLAircraft::GetEmitterCategory() const {
    switch (category) {
        case DecodedADSLPacket::kCategoryLightFixedWing:
            return ADSBTypes::kEmitterCategoryLight;
        case DecodedADSLPacket::kCategorySmallToHeavyFixedWing:
            return ADSBTypes::kEmitterCategoryMedium1;
        case DecodedADSLPacket::kCategoryLightRotorcraft:
        case DecodedADSLPacket::kCategoryHeavyRotorcraft:
        case DecodedADSLPacket::kCategoryGyrocopter:
        case DecodedADSLPacket::kCategoryEVTOL:
            return ADSBTypes::kEmitterCategoryRotorcraft;
        case DecodedADSLPacket::kCategoryGlider:
            return ADSBTypes::kEmitterCategoryGliderSailplane;
        case DecodedADSLPacket::kCategoryLighterThanAir:
            return ADSBTypes::kEmitterCategoryLighterThanAir;
        case DecodedADSLPacket::kCategoryUltralight:
        case DecodedADSLPacket::kCategoryParaglider:
        case DecodedADSLPacket::kCategoryHangGlider:
        case DecodedADSLPacket::kCategoryParamotor:
            return ADSBTypes::kEmitterCategoryUltralightHangGliderParaglider;
        case DecodedADSLPacket::kCategoryParachutist:
            return ADSBTypes::kEmitterCategoryParachutistSkydiver;
        case DecodedADSLPacket::kCategoryUASOpen:
        case DecodedADSLPacket::kCategoryUASSpecific:
        case DecodedADSLPacket::kCategoryUASCertified:
        case DecodedADSLPacket::kCategoryModelPlane:
            return ADSBTypes::kEmitterCategoryUnmannedAerialVehicle;
        default:
            return ADSBTypes::kEmitterCategoryNoCategoryInfo;
    }
}

bool AircraftDictionary::IngestADSLPacket(const RawADSLPacket& packet) {
    DecodedADSLPacket decoded(packet);
    if (!decoded.is_valid) {
        return false;
    }
    uint32_t uid = ADSLAircraft::AddressToUID(decoded.address, decoded.address_mapping);
    bool traffic = decoded.payload_type == DecodedADSLPacket::kPayloadTypeTraffic;
    if (!traffic && !ContainsAircraft(uid)) {
        return false;  // Status and other payloads only update senders already known from Traffic.
    }
    ADSLAircraft* aircraft = GetAircraftPtr<ADSLAircraft>(uid);
    if (aircraft == nullptr) {
        CONSOLE_WARNING("AircraftDictionary::IngestADSLPacket", "Unable to find or create ADS-L aircraft 0x%08lx.", uid);
        return false;
    }
    aircraft->address = decoded.address;
    aircraft->address_mapping = decoded.address_mapping;
    aircraft->last_message_timestamp_ms = get_time_since_boot_ms();
    aircraft->last_message_signal_strength_dbm = packet.sigs_dbm < INT8_MIN ? INT8_MIN : packet.sigs_dbm;
    aircraft->last_message_signal_quality_bits = packet.sigq_bits < 0 ? 0 : packet.sigq_bits;
    aircraft->channel = packet.channel;
    aircraft->protocol_version = decoded.protocol_version;
    aircraft->IncrementNumFramesReceived();

    if (traffic) {
        PositionSnapshot position_before = PositionSnapshot::Of(*aircraft);
        aircraft->ApplyTraffic(decoded);
        UpdateDistanceAndBearingIfMoved(*aircraft, position_before);
    } else if (decoded.payload_type == DecodedADSLPacket::kPayloadTypeStatus) {
        aircraft->max_protocol_version = decoded.status.max_protocol_version;
        aircraft->WriteBitFlag(ADSLAircraft::kBitFlagStatusValid, true);
    }
    return true;
}

GeometricAircraft::Quality ContactAircraft::GetQuality() const {
    Quality quality;
    const uint8_t m = horizontal_accuracy_m;
    // DO-260B NACp limits on the 95 % radius: 3, 10, 30, 92.6 and 185.2 m. The largest accuracy is 255 m.
    quality.nac_p = m == 0 ? 0 : m < 3 ? 11 : m < 10 ? 10 : m < 30 ? 9 : m <= 92 ? 8 : m <= 185 ? 7 : 6;
    return quality;
}

void ContactAircraft::ApplyContact(const SubGHzContact& contact) {
    const uint32_t now_ms = get_time_since_boot_ms();
    emitter_category = static_cast<ADSBTypes::EmitterCategory>(contact.emitter_category);
    horizontal_accuracy_m = contact.horizontal_accuracy_m;
    WriteBitFlag(kBitFlagIsAirborne, !contact.HasFlag(SubGHzContact::kOnGround));
    WriteBitFlag(kBitFlagLocalOnly, contact.HasFlag(SubGHzContact::kLocalOnly));
    WriteBitFlag(kBitFlagTest, contact.HasFlag(SubGHzContact::kTest));
    WriteBitFlag(kBitFlagTestAllOutputs, contact.HasFlag(SubGHzContact::kTestAllOutputs));

    const bool position_valid = contact.HasFlag(SubGHzContact::kPositionValid);
    if (position_valid) {
        latitude_awb = DegE7ToAWB(contact.latitude_e7);
        longitude_awb = DegE7ToAWB(contact.longitude_e7);
        last_position_update_ms = now_ms;
    }
    WriteBitFlag(kBitFlagPositionValid, position_valid);
    const bool altitude_valid = contact.HasFlag(SubGHzContact::kAltitudeValid);
    if (altitude_valid) gnss_altitude_ft = MetersToFeet(contact.altitude_m);
    WriteBitFlag(kBitFlagGNSSAltitudeValid, altitude_valid);
    const bool speed_valid = contact.HasFlag(SubGHzContact::kSpeedValid);
    if (speed_valid) {
        speed_kts = DivRound(contact.speed_cmps * 36, kMetersPerNauticalMile);
        last_velocity_update_ms = now_ms;
    }
    WriteBitFlag(kBitFlagHorizontalSpeedValid, speed_valid);
    const bool track_valid = contact.HasFlag(SubGHzContact::kTrackValid);
    if (track_valid) direction_deg = contact.track_cdeg / 100.0f;
    WriteBitFlag(kBitFlagDirectionValid, track_valid);
    const bool climb_valid = contact.HasFlag(SubGHzContact::kClimbValid);
    if (climb_valid) gnss_vertical_rate_fpm = DivRound(contact.climb_cmps * 6000, 3048);
    WriteBitFlag(kBitFlagGNSSVerticalRateValid, climb_valid);
}

bool AircraftDictionary::IngestContactPacket(const RawSubGHzPacket& packet) {
    SubGHzContact contact;
    if (!SubGHzContact::FromPacket(packet, contact)) return false;
    metrics_counter_.valid_contact_frames++;
    const uint32_t uid = ContactAircraft::AddressToUID(contact.address, contact.source, contact.address_type);
    const bool known = ContainsAircraft(uid);
    if (contact.HasFlag(SubGHzContact::kTestRemove)) {
        if (known) RemoveAircraft(uid);
        return true;
    }
    if (contact.HasFlag(SubGHzContact::kTest)) {
        if (!known && GetNumAircraft() >= kMaxNumAircraft) return true;  // Real aircraft keep their places.
        may_hold_test_contacts_ = true;  // They give way to real ones, see RemoveOldestAircraft().
    }
    ContactAircraft* aircraft = GetAircraftPtr<ContactAircraft>(uid);
    if (aircraft == nullptr) {
        CONSOLE_WARNING("AircraftDictionary::IngestContactPacket", "Unable to find or create contact 0x%08lx.", uid);
        return true;
    }
    aircraft->last_message_timestamp_ms = get_time_since_boot_ms();
    aircraft->last_message_signal_strength_dbm = packet.sigs_dbm < INT8_MIN ? INT8_MIN : packet.sigs_dbm;
    aircraft->last_message_signal_quality_bits = packet.sigq_bits < 0 ? 0 : packet.sigq_bits;
    aircraft->IncrementNumFramesReceived();
    PositionSnapshot position_before = PositionSnapshot::Of(*aircraft);
    aircraft->ApplyContact(contact);
    UpdateDistanceAndBearingIfMoved(*aircraft, position_before);
    return true;
}

bool AircraftDictionary::IngestSubGHzPacket(const RawSubGHzPacket& packet) {
    switch (packet.protocol) {
        case RawSubGHzPacket::kProtocolUATADSB: {
            DecodedUATADSBPacket decoded_packet(packet);
            if (!decoded_packet.is_valid) {
                CONSOLE_ERROR("AircraftDictionary::IngestSubGHzPacket", "Invalid UAT ADS-B packet.");
                return false;
            }
            IngestDecodedUATADSBPacket(decoded_packet);
            return true;
        }
        case RawSubGHzPacket::kProtocolADSL:
            IngestADSLPacket(RawADSLPacket(packet));
            return true;
        case RawSubGHzPacket::kProtocolContact:
            return IngestContactPacket(packet);
        default:
            CONSOLE_ERROR("AircraftDictionary::IngestSubGHzPacket", "Unknown sub-GHz protocol %u.", packet.protocol);
            return false;
    }
}
