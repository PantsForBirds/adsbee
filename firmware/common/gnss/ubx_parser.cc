#include "ubx_parser.hh"

UbxFramer::Event UbxFramer::IngestByte(uint8_t byte, uint32_t now_ms) {
    if (now_ms - last_byte_ms_ > kIdleTimeoutMs) state_ = State::kSync1;
    last_byte_ms_ = now_ms;
    switch (state_) {
        case State::kSync1:
            if (byte == kUbxSync1) state_ = State::kSync2;
            return Event::none;
        case State::kSync2:
            if (byte == kUbxSync2) {
                checksum_ = UbxChecksum();
                state_ = State::kClass;
            } else if (byte != kUbxSync1) {
                state_ = State::kSync1;
            }
            return Event::none;
        case State::kClass:
            cls_ = byte;
            state_ = State::kID;
            break;
        case State::kID:
            id_ = byte;
            state_ = State::kLengthLow;
            break;
        case State::kLengthLow:
            length_ = byte;
            state_ = State::kLengthHigh;
            break;
        case State::kLengthHigh:
            length_ |= static_cast<uint16_t>(byte) << 8;
            offset_ = 0;
            if (length_ > length_limit_) {
                state_ = State::kSync1;
                return Event::none;
            }
            state_ = length_ ? State::kPayload : State::kCkA;
            break;
        case State::kPayload:
            if (++offset_ == length_) state_ = State::kCkA;
            checksum_.Update(byte);
            return Event::payload;
        case State::kCkA:
            checksum_a_valid_ = byte == checksum_.a;
            state_ = State::kCkB;
            return Event::none;
        case State::kCkB:
            state_ = State::kSync1;
            if (!checksum_a_valid_ || byte != checksum_.b) return Event::none;
            return Event::complete;
    }
    checksum_.Update(byte);
    return Event::none;
}

void UbxParser::IngestByte(uint8_t byte, uint32_t now_ms) {
    const auto event = framer_.IngestByte(byte, now_ms);
    if (event == UbxFramer::Event::payload && framer_.payload_index() < sizeof(payload_)) {
        payload_[framer_.payload_index()] = byte;
    } else if (event == UbxFramer::Event::complete) {
        const uint16_t length = framer_.length();
        const uint16_t stored = length < sizeof(payload_) ? length : sizeof(payload_);
        listener_.OnUbxMessage({framer_.cls(), framer_.id(), length, stored, payload_});
    }
}
