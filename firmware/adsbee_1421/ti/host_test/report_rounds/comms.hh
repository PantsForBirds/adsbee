#pragma once

// The 1421's CommsManager with the real reporting functions and a simulated console UART: a TX ring that empties at a
// baud rate. A report that would have to wait for room, as iface_write() does, is counted.

#include <cinttypes>
#include <cstdio>
#include <functional>
#include <string>

#include "aircraft_dictionary_config.hh"
#include "composite_array.hh"
#include "hal.hh"
#include "report_pacing.hh"
#include "settings.hh"

class CommsManager {
   public:
    static constexpr bool kReportsOnOneSink = true;

    // Test side.
    std::string sent;
    uint32_t baud = 0;     // 0: the ring is always empty.
    uint32_t cost_us = 0;  // Time to write one report.
    uint32_t waits = 0;    // Reports that found no room.
    uint32_t sends = 0;
    uint16_t most_queued = 0;
    std::string log;
    std::function<void()> on_send;

    void Drain() {
        const uint64_t bytes = (host_time_us - drained_us_) * baud / 10000000;
        if (baud == 0 || bytes >= queued_) {
            queued_ = 0;
            drained_us_ = host_time_us;
        } else if (bytes > 0) {
            queued_ -= static_cast<uint16_t>(bytes);
            drained_us_ += bytes * 10000000 / baud;
        }
    }
    uint16_t Queued() {
        Drain();
        return queued_;
    }

    // One main loop pass, as CommsManager::Update() drives the reports.
    void Update(SettingsManager::ReportingProtocol protocol) {
        const uint32_t timestamp_ms = get_time_since_boot_ms();
        if (ReportRoundActive() || timestamp_ms - last_raw_report_check_timestamp_ms_ > kRawReportingCheckIntervalMs) {
            last_raw_report_check_timestamp_ms_ = timestamp_ms;
            StartOrGoOn(protocol);
        }
    }
    void StartOrGoOn(SettingsManager::ReportingProtocol protocol) {
        uint8_t buf[sizeof(CompositeArray::RawPackets::Header)];
        CompositeArray::RawPackets none =
            CompositeArray::PackRawPacketsBuffer(buf, sizeof(buf), nullptr, nullptr, nullptr);
        ReportSinkInfo sink = {SettingsManager::kConsole, protocol};
        UpdateReporting(&sink, 1, &none);
    }
    void MakeRoundDue() { last_locally_decoded_report_timestamp_ms_ = get_time_since_boot_ms() - 1000; }

    bool HasRoomForReports() const {
        const_cast<CommsManager*>(this)->Drain();
        return ReportPacing::HasRoom(queued_);
    }

#include "comms_reporting.hh"

    bool SendBuf(ReportSink, const char* buf, uint16_t len, uint16_t = 1) {
        if (on_send) on_send();
        host_time_us += cost_us;
        Drain();
        waits += ReportPacing::kTxRingBytes - 1 - queued_ < len;
        if (baud != 0) queued_ += len;
        if (queued_ > most_queued) most_queued = queued_;
        sent.append(buf, len);
        sends++;
        return true;
    }

   private:
    uint16_t queued_ = 0;
    uint64_t drained_us_ = 0;

    uint32_t last_raw_report_check_timestamp_ms_ = 0;
    uint32_t last_locally_decoded_report_timestamp_ms_ = 0;
    uint32_t report_uids_[kMaxReportUIDs];
    uint16_t report_uids_count_ = 0;
    uint16_t csbee_report_uid_index_ = 0;
    uint16_t mavlink1_report_uid_index_ = 0;
    uint16_t mavlink2_report_uid_index_ = 0;
    uint16_t gdl90_report_uid_index_ = 0;
    uint32_t gdl90_ownship_icao_ = UINT32_MAX;
    uint16_t aircraftjson_report_uid_index_ = 0;
    uint16_t asterix_report_uid_index_ = 0;
    bool csbee_round_active_ = false;
    bool mavlink1_round_active_ = false;
    bool mavlink2_round_active_ = false;
    bool gdl90_round_active_ = false;
    bool aircraftjson_round_active_ = false;
    bool asterix_round_active_ = false;
    bool csbee_overrun_reported_ = false;
    bool mavlink1_overrun_reported_ = false;
    bool mavlink2_overrun_reported_ = false;
    bool gdl90_overrun_reported_ = false;
    bool aircraftjson_overrun_reported_ = false;
    bool asterix_overrun_reported_ = false;
};

extern CommsManager comms_manager;

#define HOST_LOG(tag, format, ...)                                                     \
    do {                                                                               \
        char line[300];                                                                \
        snprintf(line, sizeof(line), tag ": " format "\n" __VA_OPT__(, ) __VA_ARGS__); \
        comms_manager.log += line;                                                     \
    } while (0)
#define CONSOLE_INFO(tag, format, ...)    HOST_LOG(tag, format __VA_OPT__(, ) __VA_ARGS__)
#define CONSOLE_WARNING(tag, format, ...) HOST_LOG(tag, format __VA_OPT__(, ) __VA_ARGS__)
#define CONSOLE_ERROR(tag, format, ...)   HOST_LOG(tag, format __VA_OPT__(, ) __VA_ARGS__)
#define CONSOLE_PRINTF(format, ...)       printf(format __VA_OPT__(, ) __VA_ARGS__)
