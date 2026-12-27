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
    // Quiet time, from a packet's sync edge. The slowest request keeps the LR2021 busy for 27 us, and NSS rises up to
    // 14 us after the look at the newest edge (measured).
    static constexpr uint32_t kQuietFromTicks = 70 * kTicksPerUs;
    static constexpr uint32_t kQuietToTicks = 118 * kTicksPerUs;
    // The next packet's edge comes later than this: its preamble follows the packet's end.
    static constexpr uint32_t kNextEdgeTicks = 122 * kTicksPerUs;
    // From the start of a clear until the sync line is low. Measured in dense traffic, 500,000 clears: 23 to 28 us
    // mostly, and up to 40.4 us when the LR2021 is busy with the end of a packet.
    static constexpr uint32_t kClearTicks = 45 * kTicksPerUs;
    // Longest wait for a packet that started unseen.
    static constexpr uint32_t kMaxUnseenTicks = kQuietToTicks + kClearTicks;

    // Ticks until a slow request may end (0: now): not at the end of the newest packet, nor where one that started
    // unseen may end.
    uint32_t EndHoldTicks(uint32_t now, uint32_t newest_edge_age) {
        const uint32_t seen = HoldTicks(newest_edge_age);
        const uint32_t unseen = UnseenTicks(now, newest_edge_age);
        // It may have started any time since the newest packet was over.
        return unseen > seen && newest_edge_age >= kNextEdgeTicks + kQuietFromTicks ? unseen : seen;
    }

    // The same for the packet of the newest sync edge alone, by its age.
    static constexpr uint32_t HoldTicks(uint32_t newest_edge_age) {
        return newest_edge_age >= kQuietFromTicks && newest_edge_age < kQuietToTicks ? kQuietToTicks - newest_edge_age
                                                                                    : 0;
    }

    // The sync line stays high from an edge until the LR2021's latch is cleared. A packet that starts meanwhile, after
    // the one of that edge, is not seen. Call one of these with the newest edge's age:
    // when a clear starts: the line is low kClearTicks later at the latest,
    void OnClearStarted(uint32_t now, uint32_t newest_edge_age) { Note(now, newest_edge_age, kClearTicks); }
    // or when the line has been cleared.
    void OnLineCleared(uint32_t now, uint32_t newest_edge_age) { Note(now, newest_edge_age, 0); }

    // Ticks until a packet that started unseen is surely over (0: there is none). A slow request waits for that.
    uint32_t UnseenTicks(uint32_t now, uint32_t newest_edge_age) {
        const uint32_t since = (now - noted_at_) & kCounterMask;
        if (unseen_ticks_ > 0 && (since >= unseen_ticks_ || newest_edge_age < since)) {
            unseen_ticks_ = 0;  // Over: also when a newer packet was seen, as only one comes in at a time.
        }
        return unseen_ticks_ > 0 ? unseen_ticks_ - since : 0;
    }

   private:
    void Note(uint32_t now, uint32_t newest_edge_age, uint32_t line_low_in) {
        if (newest_edge_age + line_low_in >= kNextEdgeTicks) {
            unseen_ticks_ = line_low_in + kQuietToTicks;  // From the latest start that stays unseen.
            noted_at_ = now & kCounterMask;
        }
    }

    uint32_t unseen_ticks_ = 0;  // How long an unseen packet can last from noted_at_ on (0: there is none).
    uint32_t noted_at_ = 0;
};
