#pragma once

#include <cstdint>

/**
 * ICAO addresses of aircraft that a full aircraft dictionary removed. A reply carries its address only in its parity
 * field, so it is valid only if the address is known: these keep the replies of removed aircraft valid for as long as
 * the dictionary would have.
 */
class EvictedAddresses {
   public:
    static constexpr uint16_t kNumSlotBits = 10;
    static constexpr uint16_t kNumSlots = 1 << kNumSlotBits;
    static constexpr uint16_t kNumWays = 4;  // Slots an address can be in.

    /**
     * @param[in] address 24-bit ICAO address.
     * @param[in] last_message_ms When it was last heard, in ms.
     * @param[in] now_ms Current time, in ms.
     */
    void Add(uint32_t address, uint32_t last_message_ms, uint32_t now_ms) {
        const uint8_t now = ToUnits(now_ms);
        const uint8_t age = now - ToUnits(last_message_ms);
        uint32_t* slot = nullptr;
        uint8_t slot_age = age;  // A slot heard more recently is kept.
        for (uint32_t* s = Set(address); s < Set(address) + kNumWays; s++) {
            if (*s == 0 || Address(*s) == address) {
                slot = s;
                if (*s != 0) break;
                slot_age = UINT8_MAX;
            } else if (static_cast<uint8_t>(now - Units(*s)) >= slot_age) {
                slot = s;
                slot_age = now - Units(*s);
            }
        }
        if (slot != nullptr) *slot = address | static_cast<uint32_t>(ToUnits(last_message_ms)) << 24;
    }

    /**
     * Whether the address was heard within kMaxAgeUnits. If so, it is now heard again.
     */
    bool Refresh(uint32_t address, uint32_t now_ms) {
        for (uint32_t* s = Set(address); s < Set(address) + kNumWays; s++) {
            if (*s == 0 || Address(*s) != address) continue;
            if (static_cast<uint8_t>(ToUnits(now_ms) - Units(*s)) > kMaxAgeUnits) return false;
            *s = address | static_cast<uint32_t>(ToUnits(now_ms)) << 24;
            return true;
        }
        return false;
    }

    /**
     * Frees the slots of addresses not heard for longer than kMaxAgeUnits. Call at least every minute: the time in a
     * slot wraps after 262 s.
     */
    void RemoveExpired(uint32_t now_ms) {
        const uint8_t now = ToUnits(now_ms);
        for (uint32_t& s : slots_) {
            if (static_cast<uint8_t>(now - Units(s)) > kMaxAgeUnits) s = 0;
        }
    }

    void Clear() {
        for (uint32_t& s : slots_) s = 0;
    }

   private:
    static constexpr uint8_t kMaxAgeUnits = 58;  // 60 s, like AircraftDictionaryConfig::aircraft_prune_interval_ms.

    static uint8_t ToUnits(uint32_t time_ms) { return time_ms >> 10; }  // 1.024 s.
    static uint32_t Address(uint32_t slot) { return slot & 0xFFFFFF; }
    static uint8_t Units(uint32_t slot) { return slot >> 24; }
    uint32_t* Set(uint32_t address) {
        // Two rounds: aircraft addresses come in regular blocks, which one multiplication can put into few sets.
        uint32_t hash = address * 0x9E3779B1u;
        hash = (hash ^ hash >> 15) * 0x85EBCA6Bu;
        return &slots_[(hash >> (32 - kNumSlotBits)) & ~(kNumWays - 1u)];
    }

    uint32_t slots_[kNumSlots] = {};  // Address in the low 24 bits, time last heard in the top 8. 0: free.
};
