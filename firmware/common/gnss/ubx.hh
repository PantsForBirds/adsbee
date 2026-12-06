#pragma once

#include <cstdint>

// u-blox UBX protocol framing: sync 0xB5 0x62, class, id, little-endian length, payload, 8-bit Fletcher checksum.
namespace UBX {

static constexpr uint8_t kSync1 = 0xB5;
static constexpr uint8_t kSync2 = 0x62;
static constexpr uint16_t kFrameOverhead = 8;  // Sync, class, id, length, checksum.

static constexpr uint8_t kClassAck = 0x05;
static constexpr uint8_t kClassCfg = 0x06;
static constexpr uint8_t kClassMon = 0x0A;
static constexpr uint8_t kIdAckNak = 0x00;
static constexpr uint8_t kIdAckAck = 0x01;
static constexpr uint8_t kIdCfgValset = 0x8A;
static constexpr uint8_t kIdCfgValget = 0x8B;
static constexpr uint8_t kIdMonVer = 0x04;

// Fletcher checksum over class, id, length and payload.
struct Checksum {
    uint8_t a = 0, b = 0;
    void Update(uint8_t byte) {
        a = static_cast<uint8_t>(a + byte);
        b = static_cast<uint8_t>(b + a);
    }
};

/**
 * Writes one frame into buf.
 * @param[in] buf_size At least length + kFrameOverhead.
 * @retval Frame size, or 0 if it doesn't fit.
 */
uint16_t WriteFrame(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t length, uint8_t* buf,
                    uint16_t buf_size);

// One checksum-verified frame. payload holds the first `stored` of `length` payload bytes.
struct Message {
    uint8_t cls = 0, id = 0;
    uint16_t length = 0, stored = 0;
    const uint8_t* payload = nullptr;
    bool Is(uint8_t want_cls, uint8_t want_id) const { return cls == want_cls && id == want_id; }
};

// Finds UBX frames in a byte stream that also carries NMEA.
class Parser {
   public:
    static constexpr uint16_t kPayloadMaxLen = 128;  // Longer payloads are checked but only partly stored.
    static constexpr uint16_t kLengthLimit = 1024;   // A longer length is a corrupt header: resync.
    static constexpr uint32_t kIdleTimeoutMs = 1000;  // A frame that stalls this long is dropped.

    /**
     * @param[in] message Set to the frame when one completes.
     * @retval True if byte completed a valid frame.
     */
    bool IngestByte(uint8_t byte, uint32_t now_ms, Message& message);
    void Resync() { state_ = State::kSync1; }
    bool InFrame() const { return state_ != State::kSync1; }

   private:
    enum class State : uint8_t { kSync1, kSync2, kClass, kId, kLength1, kLength2, kPayload, kChecksumA, kChecksumB };
    State state_ = State::kSync1;
    uint8_t cls_ = 0, id_ = 0;
    uint16_t length_ = 0, offset_ = 0;
    Checksum checksum_;
    bool checksum_a_ok_ = false;
    uint32_t last_byte_ms_ = 0;
    uint8_t payload_[kPayloadMaxLen] = {};
};

}  // namespace UBX
