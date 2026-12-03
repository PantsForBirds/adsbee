#pragma once

#include <cstddef>
#include <cstdint>

// 8-bit Fletcher checksum over a UBX frame's class, id, length and payload bytes.
struct UbxChecksum {
    uint8_t a = 0, b = 0;
    void Update(uint8_t byte) {
        a = static_cast<uint8_t>(a + byte);
        b = static_cast<uint8_t>(b + a);
    }
};

inline constexpr uint8_t kUbxSync1 = 0xb5, kUbxSync2 = 0x62;

template <typename PutByte>
void WriteUbxFrame(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t length, PutByte put) {
    put(kUbxSync1);
    put(kUbxSync2);
    UbxChecksum checksum;
    auto checked = [&](uint8_t byte) { checksum.Update(byte); put(byte); };
    checked(cls);
    checked(id);
    checked(static_cast<uint8_t>(length));
    checked(static_cast<uint8_t>(length >> 8));
    for (uint16_t i = 0; i < length; ++i) checked(payload[i]);
    put(checksum.a);
    put(checksum.b);
}

// One checksum-verified UBX frame. payload holds the first stored bytes of a length byte payload.
struct UbxMessage {
    uint8_t cls = 0, id = 0;
    uint16_t length = 0, stored = 0;
    const uint8_t* payload = nullptr;
    bool is_message_type(uint8_t want_cls, uint8_t want_id) const { return cls == want_cls && id == want_id; }
};

class UbxFramer {
   public:
    enum class Event { none, payload, complete };
    static constexpr uint16_t kLengthMax = 1024;
    static constexpr uint32_t kIdleTimeoutMs = 1000;

    explicit UbxFramer(uint16_t length_limit = kLengthMax) : length_limit_(length_limit) {}
    Event IngestByte(uint8_t byte, uint32_t now_ms);
    void Resync() { state_ = State::kSync1; }
    bool InFrame() const { return state_ != State::kSync1; }
    uint8_t cls() const { return cls_; }
    uint8_t id() const { return id_; }
    uint16_t length() const { return length_; }
    uint16_t payload_index() const { return offset_ - 1; }

   private:
    enum class State : uint8_t { kSync1, kSync2, kClass, kID, kLengthLow, kLengthHigh, kPayload, kCkA, kCkB };
    State state_ = State::kSync1;
    uint8_t cls_ = 0, id_ = 0;
    uint16_t length_ = 0, offset_ = 0;
    const uint16_t length_limit_;
    UbxChecksum checksum_;
    bool checksum_a_valid_ = false;
    uint32_t last_byte_ms_ = 0;
};

class UbxParser {
   public:
    static constexpr size_t kPayloadMaxLen = 640;

    class Listener {
       public:
        virtual ~Listener() = default;
        virtual void OnUbxMessage(const UbxMessage& message) = 0;
    };

    explicit UbxParser(Listener& listener) : listener_(listener) {}
    void IngestByte(uint8_t byte, uint32_t now_ms);
    void Resync() { framer_.Resync(); }
    bool InFrame() const { return framer_.InFrame(); }

   private:
    Listener& listener_;
    UbxFramer framer_;
    uint8_t payload_[kPayloadMaxLen] = {};
};
