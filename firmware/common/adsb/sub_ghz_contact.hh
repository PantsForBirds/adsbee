#pragma once

#include <cstdint>
#include <cstring>
#include <type_traits>

#include "uat_packet.hh"

// Label of the source: the name of the sub-GHz receiver this build was made with. Stock builds have none.
#ifndef SUB_GHZ_RECEIVER_NAME
#define SUB_GHZ_RECEIVER_NAME "custom"
#endif

/**
 * One aircraft, as decoded by a sub-GHz receiver that isn't built in. A receiver turns its packets into contacts, and
 * everything behind it (dictionaries, outputs, web map) knows only contacts. Contacts travel in the buffer of a
 * RawSubGHzPacket (kProtocolContact), so they use the queues and CompositeArray section of UAT and ADS-L packets.
 */
struct SubGHzContact {
    // Where contacts come from. Picks their names in the outputs (kSubGHzContactSources). At most 4: 2 bits in the UID.
    enum Source : uint8_t { kSourceCustom = 0, kNumSources };

    enum AddressType : uint8_t {
        kAddressICAO = 0,
        kAddressDevice = 1,  // Fixed address of the sending device.
        kAddressRandom = 2,  // Changes, e.g. for privacy.
        kAddressTest = 3,    // AT+CONTACT_TEST. Never from a receiver.
    };

    enum Flag : uint16_t {
        kPositionValid = 1 << 0,
        kAltitudeValid = 1 << 1,
        kTrackValid = 1 << 2,
        kSpeedValid = 1 << 3,
        kClimbValid = 1 << 4,
        kOnGround = 1 << 5,
        kLocalOnly = 1 << 6,  // Not for network feeds. On by default: a receiver clears it if the sender allows them.
        kTest = 1 << 7,       // Simulated aircraft (AT+CONTACT_TEST). Goes with kAddressTest.
        // Test contacts only.
        kTestAllOutputs = 1 << 8,  // Also for the outputs AircraftDictionary::MayReport() holds back.
        kTestRemove = 1 << 9,      // The test is over, remove the aircraft.
    };

    // Test contacts have an address type of their own, so they never share an entry with a real aircraft, and these
    // addresses, which no state assigns.
    static constexpr uint32_t kTestAddressBase = 0xFFFF00;
    static constexpr uint8_t kMaxTestContacts = 16;

    uint32_t address = 0;  // 24 bits.
    int32_t latitude_e7 = 0;
    int32_t longitude_e7 = 0;
    int32_t altitude_m = 0;  // Above the WGS-84 ellipsoid.
    uint16_t flags = kLocalOnly;
    uint16_t track_cdeg = 0;  // True, 0 to 35999.
    uint16_t speed_cmps = 0;  // Over ground.
    int16_t climb_cmps = 0;   // Positive up.
    AddressType address_type = kAddressDevice;
    Source source = kSourceCustom;
    uint8_t emitter_category = 0;       // ADSBTypes::EmitterCategory.
    uint8_t horizontal_accuracy_m = 0;  // Radius with 95 % probability, 0: unknown.

    inline bool HasFlag(Flag flag) const { return flags & flag; }

    /**
     * Whether the fields are in range and the test marks agree. The dictionary drops any other contact.
     */
    bool IsValid() const {
        const bool test_address =
            address >= kTestAddressBase && address < kTestAddressBase + kMaxTestContacts;
        const bool test = HasFlag(kTest);
        return address <= 0xFFFFFF && source < kNumSources && address_type <= kAddressTest &&
               emitter_category <= ADSBTypes::kEmitterCategoryLineObstacle &&
               test == (address_type == kAddressTest) && (!test || test_address) &&
               (test || !(flags & (kTestAllOutputs | kTestRemove))) &&
               (!HasFlag(kPositionValid) || (latitude_e7 >= -900000000 && latitude_e7 <= 900000000 &&
                                             longitude_e7 >= -1800000000 && longitude_e7 <= 1800000000)) &&
               (!HasFlag(kAltitudeValid) || (altitude_m >= -1000 && altitude_m <= 100000)) &&
               (!HasFlag(kTrackValid) || track_cdeg < 36000);
    }

    RawSubGHzPacket ToPacket(int16_t sigs_dbm = INT16_MIN, int16_t sigq_bits = 0) const;

    /**
     * Reads the contact in a packet.
     * @retval False if the packet doesn't hold a valid contact.
     */
    static bool FromPacket(const RawSubGHzPacket& packet, SubGHzContact& contact);
};
static_assert(std::is_trivially_copyable_v<SubGHzContact>);
static_assert(sizeof(SubGHzContact) == 28, "Both processors read a contact with the same layout.");
static_assert(sizeof(SubGHzContact) <= RawSubGHzPacket::kMaxPacketNumBytes, "A contact travels in one packet.");

inline RawSubGHzPacket SubGHzContact::ToPacket(int16_t sigs_dbm, int16_t sigq_bits) const {
    RawSubGHzPacket packet;
    memcpy(packet.buffer, this, sizeof(*this));
    packet.buffer_len_bytes = sizeof(*this);
    packet.protocol = RawSubGHzPacket::kProtocolContact;
    packet.sigs_dbm = sigs_dbm;
    packet.sigq_bits = sigq_bits;
    return packet;
}

inline bool SubGHzContact::FromPacket(const RawSubGHzPacket& packet, SubGHzContact& contact) {
    if (packet.protocol != RawSubGHzPacket::kProtocolContact || packet.buffer_len_bytes != sizeof(contact)) {
        return false;
    }
    memcpy(&contact, packet.buffer, sizeof(contact));
    return contact.IsValid();
}

// How the outputs name each source. A new source is one more row.
struct SubGHzContactSourceInfo {
    const char* at_name;         // AT+CONTACT_TEST.
    char csbee_letter;           // CSBee sentence, "#X:".
    const char* json_type;       // Aircraft JSON "type".
    uint8_t asterix_service_id;  // I021/015.
};
inline constexpr SubGHzContactSourceInfo kSubGHzContactSources[] = {
    {"CUSTOM", 'X', "custom", 7},
};
static_assert(sizeof(kSubGHzContactSources) / sizeof(kSubGHzContactSources[0]) == SubGHzContact::kNumSources);
