#pragma once

#include <cstdint>
#include <string_view>

// GNSS settings values both products' SettingsManagers share. Stored in flash: append values, don't renumber.
struct GNSSSettingsOptions {
    enum GNSSReceiverType : uint8_t {
        kGNSSReceiverNone = 0,
        kGNSSReceiverGeneric,
        kGNSSReceiverUBXMIA,  // u-blox MAX-M10S.
    };

    /**
     * Helper function for converting a GNSSReceiverType to its AT command value string. Returns "NONE" for
     * out-of-range values (e.g. from a corrupted settings blob) so the AT dump stays replayable.
     * @param[in] type GNSSReceiverType to convert to a string.
     * @retval String representation of the GNSSReceiverType, as it would be used in an AT command.
     */
    static inline const char* GNSSReceiverTypeToStr(GNSSReceiverType type) {
        switch (type) {
            case kGNSSReceiverGeneric:
                return "GENERIC";
            case kGNSSReceiverUBXMIA:
                return "UBX_MIA";
            case kGNSSReceiverNone:
            default:
                return "NONE";
        }
    }

    /**
     * Parses an AT+GNSS receiver type.
     * @retval False if str is not NONE, GENERIC or UBX_MIA.
     */
    static inline bool GNSSReceiverTypeFromStr(std::string_view str, GNSSReceiverType& type) {
        for (GNSSReceiverType t : {kGNSSReceiverNone, kGNSSReceiverGeneric, kGNSSReceiverUBXMIA}) {
            if (str == GNSSReceiverTypeToStr(t)) {
                type = t;
                return true;
            }
        }
        return false;
    }
};
