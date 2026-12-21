#include "m10_receiver.hh"

namespace {

constexpr uint8_t kCfgLayerRam = 0x01;
constexpr uint8_t kCfgLayerBbr = 0x02;  // Battery-backed RAM: the receiver starts at this rate while V_BCKP holds.
constexpr uint8_t kCfgGetLayerRam = 0x00;
constexpr uint16_t kCfgHeaderLen = 4;  // Version, layer(s), two reserved or position bytes.

// Bytes a configuration value takes, from bits 30..28 of its key. 0 for an invalid key.
constexpr uint8_t CfgValueSize(uint32_t key) {
    constexpr uint8_t kSizes[8] = {0, 1, 1, 2, 4, 8, 0, 0};
    return kSizes[(key >> 28) & 0x7];
}

uint16_t AppendLE(uint8_t* buf, uint16_t offset, uint64_t value, uint8_t size) {
    for (uint8_t i = 0; i < size; i++) buf[offset++] = static_cast<uint8_t>(value >> (8 * i));
    return offset;
}

uint32_t ReadU32LE(const uint8_t* bytes) {
    return uint32_t(bytes[0]) | (uint32_t(bytes[1]) << 8) | (uint32_t(bytes[2]) << 16) | (uint32_t(bytes[3]) << 24);
}

bool IsAckFor(const UBX::Message& message, uint8_t id) {
    return message.cls == UBX::kClassAck && message.length == 2 && message.payload[0] == UBX::kClassCfg &&
           message.payload[1] == id;
}

}  // namespace

M10Receiver::M10Receiver(M10Port& port, const uint32_t* probe_rates, uint8_t num_probe_rates) : port_(port) {
    for (uint8_t i = 0; i < num_probe_rates && i < kMaxProbeRates; i++) probe_rates_[num_probe_rates_++] = probe_rates[i];
}

void M10Receiver::Start(uint32_t baud, uint32_t now_ms) {
    target_baud_ = baud;
    backoff_ms_ = kMinBackoffMs;
    state_start_ms_ = now_ms;
    StartRound();
}

void M10Receiver::StartRound() {
    round_size_ = 0;
    auto add = [this](uint32_t rate) {
        if (rate == 0) return;
        for (uint8_t i = 0; i < round_size_; i++) {
            if (round_[i] == rate) return;
        }
        round_[round_size_++] = rate;
    };
    add(port_.baudrate());
    add(target_baud_);
    for (uint8_t i = 0; i < num_probe_rates_; i++) add(probe_rates_[i]);
    probe_index_ = 0;
    profile_written_ = false;
    parser_.Resync();
    state_ = State::kProbe;
}

bool M10Receiver::SendConfig(bool set) {
    // VALSET: version 0, layers, 2 reserved, then key + value per item. VALGET: version 0, layer, position 0, keys.
    uint8_t payload[kCfgHeaderLen + kNumProfileItems * (4 + 8)] = {0, set ? kCfgLayerRam : kCfgGetLayerRam, 0, 0};
    uint16_t length = kCfgHeaderLen;
    for (const ConfigItem& item : kProfile) {
        length = AppendLE(payload, length, item.key, 4);
        if (set) length = AppendLE(payload, length, item.value, CfgValueSize(item.key));
    }
    return port_.SendUbx(UBX::kClassCfg, set ? UBX::kIdCfgValset : UBX::kIdCfgValget, payload, length);
}

void M10Receiver::Update(uint32_t now_ms) {
    const uint32_t elapsed_ms = now_ms - state_start_ms_;
    auto enter = [&](State next) {
        state_ = next;
        state_start_ms_ = now_ms;
    };
    switch (state_) {
        case State::kIdle:
            break;
        case State::kProbe: {
            if (probe_index_ >= round_size_) {
                enter(State::kBackoff);
                break;
            }
            const uint32_t rate = round_[probe_index_];
            if (port_.baudrate() != rate) {
                if (!port_.SetBaudrate(rate)) break;
                parser_.Resync();
            }
            if (port_.SendUbx(UBX::kClassMon, UBX::kIdMonVer, nullptr, 0)) enter(State::kAwaitProbe);
            break;
        }
        case State::kAwaitProbe:
            if (elapsed_ms >= kProbeTimeoutMs) {
                probe_index_++;
                enter(State::kProbe);
            }
            break;
        case State::kBackoff:
            if (elapsed_ms >= backoff_ms_) {
                backoff_ms_ = backoff_ms_ * 2 > kMaxBackoffMs ? kMaxBackoffMs : backoff_ms_ * 2;
                StartRound();
                state_start_ms_ = now_ms;
            }
            break;
        case State::kSetBaud: {
            uint8_t payload[kCfgHeaderLen + 8] = {0, kCfgLayerRam | kCfgLayerBbr, 0, 0};
            uint16_t length = AppendLE(payload, kCfgHeaderLen, kCfgUart1Baudrate, 4);
            length = AppendLE(payload, length, target_baud_, 4);
            if (port_.SendUbx(UBX::kClassCfg, UBX::kIdCfgValset, payload, length)) enter(State::kDrainBaud);
            break;
        }
        case State::kDrainBaud:
            // The receiver acknowledges at either rate; the probe at the new rate is the check.
            if (port_.Transmitting()) {
                state_start_ms_ = now_ms;
            } else if (elapsed_ms >= kBaudSwitchSettleMs) {
                enter(State::kSwitchBaud);
            }
            break;
        case State::kSwitchBaud:
            if (port_.SetBaudrate(target_baud_)) {
                StartRound();
                state_start_ms_ = now_ms;
            }
            break;
        case State::kGetConfig:
        case State::kSetConfig:
            if (SendConfig(state_ == State::kSetConfig)) {
                enter(state_ == State::kSetConfig ? State::kAwaitAck : State::kAwaitConfig);
            }
            break;
        case State::kAwaitConfig:
        case State::kAwaitAck:
            if (elapsed_ms >= kReplyTimeoutMs) {
                StartRound();
                state_start_ms_ = now_ms;
            }
            break;
        case State::kReady:
            if (now_ms - last_nmea_ms_ >= kSilenceTimeoutMs) {
                StartRound();
                state_start_ms_ = now_ms;
            }
            break;
    }
}

bool M10Receiver::Ingest(uint8_t byte, uint32_t now_ms) {
    const bool nmea = !parser_.InFrame() && byte != UBX::kSync1;
    UBX::Message message;
    if (parser_.IngestByte(byte, now_ms, message)) OnMessage(message, now_ms);
    return nmea;
}

void M10Receiver::OnMessage(const UBX::Message& message, uint32_t now_ms) {
    auto enter = [&](State next) {
        state_ = next;
        state_start_ms_ = now_ms;
    };
    switch (state_) {
        case State::kAwaitProbe:
            if (!message.Is(UBX::kClassMon, UBX::kIdMonVer)) break;
            backoff_ms_ = kMinBackoffMs;
            enter(port_.baudrate() == target_baud_ ? State::kGetConfig : State::kSetBaud);
            break;
        case State::kAwaitConfig:
            if (message.Is(UBX::kClassCfg, UBX::kIdCfgValget)) {
                // Written once and still different: leave it, NMEA output decides whether the receiver is usable.
                const bool done = ProfileMatches(message) || profile_written_;
                if (done) last_nmea_ms_ = now_ms;
                enter(done ? State::kReady : State::kSetConfig);
            } else if (IsAckFor(message, UBX::kIdCfgValget) && message.id == UBX::kIdAckNak) {
                enter(State::kSetConfig);
            }
            break;
        case State::kAwaitAck:
            if (!IsAckFor(message, UBX::kIdCfgValset)) break;
            if (message.id == UBX::kIdAckAck) {
                profile_written_ = true;
                enter(State::kGetConfig);
            } else {
                last_nmea_ms_ = now_ms;
                enter(State::kReady);
            }
            break;
        default:
            break;
    }
}

bool M10Receiver::ProfileMatches(const UBX::Message& message) {
    if (message.stored != message.length || message.length < kCfgHeaderLen || message.payload[0] != 1 ||
        message.payload[1] != kCfgGetLayerRam) {
        return false;
    }
    uint16_t matched = 0;
    for (uint16_t pos = kCfgHeaderLen; pos < message.length;) {
        if (message.length - pos < 4) return false;
        const uint32_t key = ReadU32LE(message.payload + pos);
        const uint8_t size = CfgValueSize(key);
        if (size == 0 || message.length - pos < 4 + size) return false;
        uint64_t value = 0;
        for (uint8_t i = 0; i < size; i++) value |= uint64_t(message.payload[pos + 4 + i]) << (8 * i);
        pos += 4 + size;
        for (const ConfigItem& item : kProfile) {
            if (item.key != key) continue;
            if (item.value != value) return false;
            matched++;
        }
    }
    return matched == kNumProfileItems;
}
