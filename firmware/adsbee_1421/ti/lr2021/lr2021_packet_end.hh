#pragma once

// Keeps slow requests to the LR2021 away from the end of a packet.
//
// The LR2021 starts to work on a frame when NSS rises. If it is still busy with it when a packet ends, it gets its
// receiver ready for the next packet late. A reply that follows closely then starts to come in and is cut off. Its
// bytes so far stay in the RX FIFO without any flag, and every packet after them is read out of place. Measured with
// two replies and one frame at a set time: GetRxFifoLevel, GetAndClearFifoIrqFlags and GetAndClearIrq leave up to 3
// bytes when NSS rises at most 117 us after a packet's sync edge and the LR2021 is still busy at the packet's end (112
// us). ClearIrq, GetStatus and answer frames are done too soon to leave any.
//
// So NSS does not rise after a slow request while a packet is about to end. Header-only, no SDK, for the host tests.
// Times are 24-bit capture timer ticks.

#include <cstdint>

class LR2021PacketEnd {
   public:
    static constexpr uint32_t kTicksPerUs = 48;
    static constexpr uint32_t kCounterMask = 0x00FFFFFF;
    // Quiet time, from a packet's sync edge. The slowest request keeps the LR2021 busy for 27 us.
    static constexpr uint32_t kQuietFromTicks = 80 * kTicksPerUs;
    static constexpr uint32_t kQuietToTicks = 118 * kTicksPerUs;
    // The next packet's edge comes later than this: its preamble follows the packet's end.
    static constexpr uint32_t kNextEdgeTicks = 122 * kTicksPerUs;

    // Ticks until a slow request may end, for the age of the newest sync edge (0: now).
    static constexpr uint32_t HoldTicks(uint32_t newest_edge_age) {
        return newest_edge_age >= kQuietFromTicks && newest_edge_age < kQuietToTicks ? kQuietToTicks - newest_edge_age
                                                                                    : 0;
    }

    // The sync line stays high from an edge until the LR2021's latch is cleared. Call this when it is cleared, with the
    // newest edge's age: if that packet is over, another one may have started unseen.
    void OnLineCleared(uint32_t now, uint32_t newest_edge_age) {
        if (newest_edge_age >= kNextEdgeTicks) {
            unseen_ = true;
            unseen_since_ = now & kCounterMask;
        }
    }

    // Ticks until a packet that started unseen is surely over (0: there is none). A slow request waits for that.
    uint32_t UnseenTicks(uint32_t now, uint32_t newest_edge_age) {
        const uint32_t since = (now - unseen_since_) & kCounterMask;
        if (unseen_ && (since >= kQuietToTicks || newest_edge_age < since)) {
            unseen_ = false;  // Over: also when a newer packet was seen, as only one comes in at a time.
        }
        return unseen_ ? kQuietToTicks - since : 0;
    }

   private:
    bool unseen_ = false;
    uint32_t unseen_since_ = 0;
};
