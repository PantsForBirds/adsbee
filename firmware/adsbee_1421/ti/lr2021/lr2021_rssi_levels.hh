#pragma once
// Matches the LR2021 signal level patch's per-packet levels (lr2021/rssi_patch/) to the packets of a FIFO read.
#include <cstdint>

#include "mode_s_packet.hh"

class LR2021RssiLevels {
   public:
    // Signal level calibration (Bee Waggler into the m1421 RF input). MODE_S mode (fixed gain) reads 2 dB low and
    // stops rising near -53 dBm; DF17 mode (AGC) reads 1 dB low and is linear to 0 dBm.
    static constexpr int16_t kOffsetModeSDb = 2;
    static constexpr int16_t kOffsetDF17Db = 1;
    static constexpr int16_t kCeilingModeSDbm = -53;  // A packet at or above it reads this, flagged saturated.
#ifdef LAB_T1861
    static inline bool lab_no_ceiling = true;  // BENCH ONLY (AT+LRX=C).
#endif

    // Sets sigs_dbm (and kFlagSigsSaturated) from the patch's level byte (-dBm, uncalibrated).
    static void SetSignalLevel(RawModeSPacket& raw_packet, uint8_t level_byte, bool df17_mode) {
        const int16_t dbm =
            static_cast<int16_t>(-static_cast<int16_t>(level_byte) + (df17_mode ? kOffsetDF17Db : kOffsetModeSDb));
#ifdef LAB_T1861
        if (lab_no_ceiling) {  // BENCH ONLY: the raw level, to find the ceiling at each gain step.
            raw_packet.sigs_dbm = dbm;
            return;
        }
#endif
        if (!df17_mode && dbm >= kCeilingModeSDbm) {
            raw_packet.sigs_dbm = kCeilingModeSDbm;
            raw_packet.flags |= RawModeSPacket::kFlagSigsSaturated;
        } else {
            raw_packet.sigs_dbm = dbm;
        }
    }

    // Packets the chip may have counted beyond a read whose count was sampled after it: the rest of a full FIFO and
    // a packet or two that ended since.
    static constexpr int8_t kMaxCountedAfterRead = 20;

    // Call once per FIFO read of num_packets with the levels (newest first) and packet count that came with it.
    // count_after_read: the count was sampled after the read (the IRQ-paced chain's GetAndClearFifoIrqFlags), so the
    // chip may also have counted packets still in the FIFO. Such a read can't line the counts up again: it only
    // checks them, and a later read sampled before its FIFO read (the loop drain's GetRxFifoLevel) lines them up.
    void BeginRead(const uint8_t* levels, uint8_t num_levels, uint8_t count, uint16_t num_packets,
                   bool count_after_read = false) {
        levels_ = levels;
        num_levels_ = num_levels;
        count_ = count;
        if (levels == nullptr || num_packets == 0) return;
        if (count_after_read) {
            const int8_t ahead = static_cast<int8_t>(count - static_cast<uint8_t>(packets_read_ + num_packets));
            if (anchor_pending_ || ahead < -1 || ahead > kMaxCountedAfterRead) {
                if (!anchor_pending_) realign_count++;
                anchor_pending_ = true;
                levels_ = nullptr;  // Not lined up: no levels for this read.
            }
            return;
        }
        // The chip counts a packet when it ends, so its count is the packets read before plus the packets of this
        // read, or one less when the last packet's end was not handled yet. Anything else means a packet was
        // counted on one side only: line the counts up again on this read.
        const int8_t ahead = static_cast<int8_t>(count - static_cast<uint8_t>(packets_read_ + num_packets));
        behind_reads_ = (ahead == -1) ? static_cast<uint8_t>(behind_reads_ + 1) : 0;
        if (anchor_pending_ || (ahead != 0 && ahead != -1) || behind_reads_ >= 3) {
            if (!anchor_pending_) realign_count++;
            anchor_pending_ = false;
            behind_reads_ = 0;
            packets_read_ = static_cast<uint8_t>(count - num_packets);
        }
    }

    // Level byte of packet i of the read, or false if the levels don't reach it. Call for i = 0, 1, ... in order.
    bool Level(uint16_t i, uint8_t* level_byte) const {
        if (levels_ == nullptr) return false;
        const uint8_t age = static_cast<uint8_t>(count_ - static_cast<uint8_t>(packets_read_ + i));  // Newest = 1.
        if (age < 1 || age > num_levels_) return false;
        *level_byte = levels_[age - 1];
        return true;
    }

    // Call after every FIFO read, with or without levels: the chip counts every packet.
    void EndRead(uint16_t num_packets) {
        packets_read_ = static_cast<uint8_t>(packets_read_ + num_packets);
        levels_ = nullptr;
    }

    // The counts must be lined up again (chip reset, FIFO flushed).
    void Reanchor() { anchor_pending_ = true; }

    uint32_t realign_count = 0;  // Counts found out of step and lined up again.

   private:
    const uint8_t* levels_ = nullptr;
    uint8_t num_levels_ = 0;
    uint8_t count_ = 0;
    uint8_t packets_read_ = 0;
    uint8_t behind_reads_ = 0;
    bool anchor_pending_ = true;
};
