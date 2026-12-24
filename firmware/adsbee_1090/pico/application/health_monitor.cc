#include "health_string.hh"

void HealthMonitor::Update(uint32_t now_ms, const Second& second) {
    current_.duration_ms = now_ms - block_start_ms_;
    current_.packets += second.packets;
    current_.valid_packets += second.valid_packets;
    current_.subg_packets += second.subg_packets;
    current_.core_0_percent_sum += second.core_0_percent;
    current_.core_1_percent_sum += second.core_1_percent;
    current_.num_seconds++;
    if (second.list_full) {
        current_.list_full = true;
        flags_ |= HealthReport::kFlagListFull;
    }
    if (second.output_dropped > 0) flags_ |= HealthReport::kFlagOutputDropped;
    if (current_.duration_ms >= kBlockMs) {
        previous_ = current_;
        current_ = Block();
        block_start_ms_ = now_ms;
    }
}

void HealthMonitor::AddESP32Status(uint32_t now_ms, const ObjectDictionary::ESP32DeviceStatus& status) {
    const uint32_t restarts = esp32_.restarts();
    esp32_.AddStatus(now_ms, status.timestamp_ms);
    if (esp32_.restarts() != restarts) feed_messages_dropped_ = 0;
    if (status.feed_messages_dropped > feed_messages_dropped_) {
        current_.feed_messages_dropped += status.feed_messages_dropped - feed_messages_dropped_;
        flags_ |= HealthReport::kFlagFeedsDropped;
    }
    feed_messages_dropped_ = status.feed_messages_dropped;
    // 0 until the ESP32 has measured it.
    const uint32_t heap_kb = status.heap_free_bytes / 1024;
    if (heap_kb > 0) {
        esp32_heap_kb_ = static_cast<uint16_t>(heap_kb);
        if (esp32_heap_kb_ < current_.esp32_heap_kb) current_.esp32_heap_kb = esp32_heap_kb_;
    }
    current_.feeds_sending |= status.feeds_sending;
    current_.feeds_dropping |= status.feeds_dropping;
    esp32_reset_reason_ = status.reset_reason;
    network_flags_ = status.network_flags;
    wifi_rssi_dbm_ = status.wifi_sta_rssi_dbm;
    feeds_connected_ = status.feeds_connected;
}

void HealthMonitor::AddSubGStatus(uint32_t now_ms, uint32_t uptime_ms) {
    const uint32_t restarts = subg_.restarts();
    subg_.AddStatus(now_ms, uptime_ms);
    if (subg_.restarts() != restarts) current_.subg_restarted = true;
}

// esp_reset_reason_t.
static HealthReport::ESP32Reset ESP32ResetFrom(uint8_t reason) {
    switch (reason) {
        case 0:
            return HealthReport::kESP32ResetUnknown;
        case 1:
            return HealthReport::kESP32ResetPowerOn;
        case 3:
            return HealthReport::kESP32ResetSoftware;
        case 4:   // Panic.
        case 15:  // Double exception.
            return HealthReport::kESP32ResetCrash;
        case 5:
        case 6:
        case 7:
            return HealthReport::kESP32ResetWatchdog;
        case 9:
        case 14:  // Power glitch.
            return HealthReport::kESP32ResetBrownout;
        default:
            return HealthReport::kESP32ResetOther;
    }
}

static HealthReport::Link LinkFrom(bool connected, bool has_address) {
    if (has_address) return HealthReport::kLinkUp;
    return connected ? HealthReport::kLinkNoAddress : HealthReport::kLinkDown;
}

void HealthMonitor::Fill(uint32_t now_ms, HealthReport& report) const {
    const Block &a = previous_, &b = current_;
    const uint32_t duration_ms = a.duration_ms + b.duration_ms;
    auto rate = [&](uint32_t count) { return HealthString::Per10s(count, duration_ms); };
    const uint32_t packets = a.packets + b.packets, valid = a.valid_packets + b.valid_packets;
    report.valid_packets = rate(valid);
    // Valid packets are counted a little after they were demodulated.
    report.valid_percent =
        packets == 0 ? HealthReport::kNoShare : static_cast<uint8_t>(valid >= packets ? 100 : valid * 100 / packets);
    report.extended_squitters = rate(a.extended_squitters + b.extended_squitters);
    const uint32_t num_levels = a.num_levels + b.num_levels;
    if (num_levels > 0) {
        report.strongest_dbm = a.strongest_dbm > b.strongest_dbm ? a.strongest_dbm : b.strongest_dbm;
        report.average_dbm = static_cast<int16_t>((a.level_sum + b.level_sum) / static_cast<int32_t>(num_levels));
    }
    report.packet_losses = rate(a.packet_losses + b.packet_losses);
    report.subg_packets = rate(a.subg_packets + b.subg_packets);
    const uint16_t num_seconds = a.num_seconds + b.num_seconds;
    if (num_seconds > 0) {
        report.core_0_percent = static_cast<uint8_t>((a.core_0_percent_sum + b.core_0_percent_sum) / num_seconds);
        report.core_1_percent = static_cast<uint8_t>((a.core_1_percent_sum + b.core_1_percent_sum) / num_seconds);
    }
    report.list_full = a.list_full || b.list_full;
    report.flags |= flags_ | (a.subg_restarted || b.subg_restarted ? HealthReport::kFlagSubGRestarted : 0);

    report.esp32 = esp32_.State(now_ms, kESP32SilentMs);
    report.esp32_reset = ESP32ResetFrom(esp32_reset_reason_);
    report.esp32_restarts = esp32_.restarts();
    report.esp32_s = esp32_.Seconds(now_ms, kESP32SilentMs);
    const uint16_t heap_kb = a.esp32_heap_kb < b.esp32_heap_kb ? a.esp32_heap_kb : b.esp32_heap_kb;
    report.esp32_heap_kb = heap_kb == UINT16_MAX ? esp32_heap_kb_ : heap_kb;
    report.wifi = LinkFrom(network_flags_ & ObjectDictionary::kNetworkFlagWiFiStationConnected,
                           network_flags_ & ObjectDictionary::kNetworkFlagWiFiStationHasIP);
    report.ethernet = LinkFrom(network_flags_ & ObjectDictionary::kNetworkFlagEthernetConnected,
                               network_flags_ & ObjectDictionary::kNetworkFlagEthernetHasIP);
    if (wifi_rssi_dbm_ != 0) report.wifi_dbm = wifi_rssi_dbm_;
    for (uint8_t i = 0; i < HealthReport::kNumFeeds; i++) {
        const uint16_t bit = 1u << i;
        report.feeds[i] = !(feeds_connected_ & bit)                         ? HealthReport::kFeedDown
                          : (a.feeds_dropping | b.feeds_dropping) & bit     ? HealthReport::kFeedDropping
                          : (a.feeds_sending | b.feeds_sending) & bit       ? HealthReport::kFeedSending
                                                                            : HealthReport::kFeedIdle;
    }
    report.feed_messages_dropped = rate(a.feed_messages_dropped + b.feed_messages_dropped);

    report.subg = subg_.State(now_ms, kSubGSilentMs);
    report.subg_restarts = subg_.restarts();
}
