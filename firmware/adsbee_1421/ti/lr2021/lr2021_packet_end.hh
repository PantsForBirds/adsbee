#pragma once

// When may a request that takes the LR2021 long be sent? Between packets.
//
// If the LR2021 is still working on a request when a packet ends, it gets its receiver ready for the next one late. A
// reply that follows closely then starts to come in and is cut off. Its bytes so far stay in the RX FIFO without any
// flag, and every packet after them is read out of place. Measured with two replies and one request at a set time:
// GetRxFifoLevel, GetAndClearFifoIrqFlags and, rarely, GetAndClearIrq do it when they are still running 112 us after a
// packet's sync edge (its end), and up to 117 us. The longer the LR2021 is late, the more bytes, one for every 8 us.
//
// A request sent while no packet is coming in is done before a packet that starts right then can end. One that finds a
// packet coming in waits for its end. Header-only, no SDK, for the host tests. Times are 24-bit capture timer ticks.

#include <cstdint>

class LR2021PacketEnd {
   public:
    static constexpr uint32_t kTicksPerUs = 48;
    static constexpr uint32_t kCounterMask = 0x00FFFFFF;
    // Sync edge to the last of the 14 bytes: 112 us. 2 us more for the edge's own delay.
    static constexpr uint32_t kPacketTicks = 114 * kTicksPerUs;

    // The sync line stays high from an edge until the LR2021's latch is cleared. Call this when the latch is cleared,
    // with the newest edge's age: if that packet is over, another one may have started unseen.
    void OnLineCleared(uint32_t now, uint32_t newest_edge_age) {
        if (newest_edge_age >= kPacketTicks) {
            unseen_ = true;
            unseen_since_ = now & kCounterMask;
        }
    }

    // Ticks until no packet can be coming in any more (0: none is, a request may go now).
    uint32_t WaitTicks(uint32_t now, uint32_t newest_edge_age) {
        if (newest_edge_age < kPacketTicks) {
            return kPacketTicks - newest_edge_age;  // Only one packet comes in at a time: no unseen one.
        }
        if (unseen_) {
            const uint32_t since = (now - unseen_since_) & kCounterMask;
            if (since < kPacketTicks) {
                return kPacketTicks - since;
            }
            unseen_ = false;  // Before the timer wraps.
        }
        return 0;
    }

    void Reset() { unseen_ = false; }

   private:
    bool unseen_ = false;
    uint32_t unseen_since_ = 0;
};
