#include "ubx.hh"

namespace UBX {

uint16_t WriteFrame(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t length, uint8_t* buf,
                    uint16_t buf_size) {
    if (buf_size < kFrameOverhead || length > buf_size - kFrameOverhead) return 0;
    uint16_t n = 0;
    buf[n++] = kSync1;
    buf[n++] = kSync2;
    const uint8_t header[4] = {cls, id, static_cast<uint8_t>(length), static_cast<uint8_t>(length >> 8)};
    Checksum checksum;
    for (uint8_t byte : header) {
        checksum.Update(byte);
        buf[n++] = byte;
    }
    for (uint16_t i = 0; i < length; i++) {
        checksum.Update(payload[i]);
        buf[n++] = payload[i];
    }
    buf[n++] = checksum.a;
    buf[n++] = checksum.b;
    return n;
}

bool Parser::IngestByte(uint8_t byte, uint32_t now_ms, Message& message) {
    if (state_ != State::kSync1 && now_ms - last_byte_ms_ > kIdleTimeoutMs) state_ = State::kSync1;
    last_byte_ms_ = now_ms;
    switch (state_) {
        case State::kSync1:
            if (byte == kSync1) state_ = State::kSync2;
            return false;
        case State::kSync2:
            if (byte == kSync2) {
                checksum_ = Checksum();
                state_ = State::kClass;
            } else if (byte != kSync1) {
                state_ = State::kSync1;
            }
            return false;
        case State::kClass:
            cls_ = byte;
            state_ = State::kId;
            break;
        case State::kId:
            id_ = byte;
            state_ = State::kLength1;
            break;
        case State::kLength1:
            length_ = byte;
            state_ = State::kLength2;
            break;
        case State::kLength2:
            length_ |= static_cast<uint16_t>(byte) << 8;
            offset_ = 0;
            if (length_ > kLengthLimit) {
                state_ = State::kSync1;
                return false;
            }
            state_ = length_ ? State::kPayload : State::kChecksumA;
            break;
        case State::kPayload:
            if (offset_ < kPayloadMaxLen) payload_[offset_] = byte;
            if (++offset_ == length_) state_ = State::kChecksumA;
            break;
        case State::kChecksumA:
            checksum_a_ok_ = byte == checksum_.a;
            state_ = State::kChecksumB;
            return false;
        case State::kChecksumB:
            state_ = State::kSync1;
            if (!checksum_a_ok_ || byte != checksum_.b) return false;
            message.cls = cls_;
            message.id = id_;
            message.length = length_;
            message.stored = length_ < kPayloadMaxLen ? length_ : kPayloadMaxLen;
            message.payload = payload_;
            return true;
    }
    checksum_.Update(byte);
    return false;
}

}  // namespace UBX
