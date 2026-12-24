// Gathers the health string (AT+HS?) from the running receiver.
#include <type_traits>

#include "adsbee.hh"
#include "ble_output_status.hh"
#include "comms.hh"
#include "cpu_utils.hh"
#include "esp32.hh"
#include "gnss_interface.hh"
#include "hard_fault.hh"
#include "hardware/structs/vreg_and_chip_reset.h"
#include "hardware/watchdog.h"
#include "health_string.hh"
#include "remote_id_guard.hh"

extern CPUMonitor core_0_monitor;
extern CPUMonitor core_1_monitor;

HealthMonitor health_monitor;
static HealthReport::StartCause start_cause = HealthReport::kStartUnknown;

void InitHealth() {
    if (watchdog_enable_caused_reboot()) {
        start_cause = HealthReport::kStartWatchdog;
    } else if (watchdog_caused_reboot()) {
        start_cause = HealthReport::kStartReboot;  // Also a crash, see GetHealthReport().
    } else if (vreg_and_chip_reset_hw->chip_reset & VREG_AND_CHIP_RESET_CHIP_RESET_HAD_RUN_BITS) {
        start_cause = HealthReport::kStartResetPin;
    } else if (vreg_and_chip_reset_hw->chip_reset & VREG_AND_CHIP_RESET_CHIP_RESET_HAD_POR_BITS) {
        start_cause = HealthReport::kStartPowerOn;
    }
}

void UpdateHealth(uint32_t now_ms) {
    const AircraftDictionary::Metrics& metrics = adsbee.aircraft_dictionary.metrics;
    HealthMonitor::Second second = {
        .packets = metrics.raw_squitter_frames + metrics.raw_extended_squitter_frames,
        .valid_packets = metrics.valid_squitter_frames + metrics.valid_extended_squitter_frames,
        .subg_packets = static_cast<uint32_t>(metrics.valid_uat_adsb_frames) + metrics.valid_uat_uplink_frames +
                        metrics.valid_adsl_frames,
        .core_0_percent = core_0_monitor.GetUsagePercent(),
        .core_1_percent = core_1_monitor.GetUsagePercent(),
        .list_full = adsbee.aircraft_dictionary.GetNumAircraft() >= AircraftDictionary::kMaxNumAircraft,
    };
    for (uint32_t dropped : comms_manager.tx_drop_count) second.output_dropped += dropped;
    health_monitor.Update(now_ms, second);
}

static HealthReport::Board GetBoard(SettingsManager::DeviceInfo& device_info) {
    switch (device_info.GetPartNumber()) {
        case SettingsManager::DeviceInfo::kPNADSBee1090:
            return HealthReport::k1090;
        case SettingsManager::DeviceInfo::kPNADSBee1090U:
            return HealthReport::k1090U;
        case SettingsManager::DeviceInfo::kPNADSBee1090UIndoorPoEFeeder:
            return HealthReport::kPoEFeeder;
        case SettingsManager::DeviceInfo::kPNADSBeem1090:
            return HealthReport::km1090;
        case SettingsManager::DeviceInfo::kPNADSBeem1090EvalBoard:
            return HealthReport::km1090Eval;
        case SettingsManager::DeviceInfo::kPNGS3MPoE:
            return HealthReport::kGS3MPoE;
        case SettingsManager::DeviceInfo::kPNADSBeeWinglet:
            return HealthReport::kWinglet;
        default:
            return HealthReport::kBoardUnknown;
    }
}

static constexpr uint16_t kRemoteIDReceiving = RemoteIDGuard::kStatusBLEActive |
                                               RemoteIDGuard::kStatusBLECodedPHYActive |
                                               RemoteIDGuard::kStatusWiFiSnifferActive;
static constexpr uint16_t kRemoteIDTransmitting = RemoteIDGuard::kStatusTxBLELegacyActive |
                                                  RemoteIDGuard::kStatusTxBLECodedActive |
                                                  RemoteIDGuard::kStatusTxWiFiBeaconActive;

static HealthReport::Service GetRemoteIDService(bool requested, uint16_t active_mask) {
    if (!requested) return HealthReport::kServiceOff;
    if (esp32_ll.remote_id_status & RemoteIDGuard::kStatusPausedLowHeap) return HealthReport::kServicePausedLowHeap;
    return esp32_ll.remote_id_status & active_mask ? HealthReport::kServiceRunning : HealthReport::kServiceNotRunning;
}

static HealthReport::Service GetBluetoothService() {
    switch (esp32_ll.ble_output_status) {
        case kBLEOutputStatusOff:
            return HealthReport::kServiceOff;
        case kBLEOutputStatusAdvertising:
        case kBLEOutputStatusConnected:
        case kBLEOutputStatusStreaming:
            return HealthReport::kServiceRunning;
        case kBLEOutputStatusBlockedByRAM:
            return HealthReport::kServicePausedLowHeap;
        default:
            return HealthReport::kServiceNotRunning;
    }
}

HealthReport GetHealthReport() {
    const SettingsManager::Settings& settings = settings_manager.settings;
    const uint32_t now_ms = get_time_since_boot_ms();
    HealthReport report;
    health_monitor.Fill(now_ms, report);

    report.version_major = object_dictionary.kFirmwareVersionMajor;
    report.version_minor = object_dictionary.kFirmwareVersionMinor;
    report.version_patch = object_dictionary.kFirmwareVersionPatch;
    report.version_rc = object_dictionary.kFirmwareVersionReleaseCandidate;
    SettingsManager::DeviceInfo device_info;
    if (settings_manager.GetDeviceInfo(device_info)) {
        report.board = GetBoard(device_info);
        report.revision = device_info.GetPartRev();
    }
    const uint8_t capabilities = esp32_ll.hardware_capabilities;
    if (capabilities & ObjectDictionary::kESP32HWCapPSRAM) {
        report.board_flags |= HealthReport::kBoardFlagPSRAM;
    } else if (bsp.esp32_has_psram && (capabilities & ObjectDictionary::kESP32HWCapReported)) {
        report.board_flags |= HealthReport::kBoardFlagPSRAMMissing;
    }
    if (adsbee.BiasTeeIsEnabled()) report.board_flags |= HealthReport::kBoardFlagBiasTee;

    report.start_cause = start_cause;
    const FaultRecord::State& fault = HardFault::BootState();
    if (fault.has_record) {
        report.start_cause = fault.record.stalled ? HealthReport::kStartCore1Stalled : HealthReport::kStartFault;
    }
    if (fault.count > 0) report.flags |= HealthReport::kFlagFaulted;
    report.uptime_s = now_ms / kMsPerSec;
    report.temperature_c = CPUMonitor::ReadTemperatureDegC();

    report.receiver_on = adsbee.Receiver1090IsEnabled();
    report.learning_trigger = adsbee.GetTLLearner().IsActive();
    report.noise_dbm = static_cast<int16_t>(adsbee.GetNoiseFloordBm());
    report.trigger_offset_mv = static_cast<uint16_t>(adsbee.GetTLOffsetMilliVolts());
    report.comparator_permille = adsbee.GetComparatorDutyPermille();

    if (!bsp.has_esp32) {
        report.esp32 = HealthReport::kNotFitted;
    } else if (esp32.firmware_update_failed) {
        report.esp32 = HealthReport::kFailed;
    } else if (!esp32.IsEnabled()) {
        report.esp32 = HealthReport::kOff;
    }
    const SettingsManager::Settings::CoreNetworkSettings& network = settings.core_network_settings;
    if (!network.wifi_sta_enabled) report.wifi = HealthReport::kLinkOff;
    if (!network.ethernet_enabled) report.ethernet = HealthReport::kLinkOff;
    report.wifi_ap = network.wifi_ap_enabled;
    report.network_time = esp32_ll.network_utc_time_valid;
    static_assert(HealthReport::kNumFeeds == SettingsManager::Settings::kMaxNumFeeds);
    for (uint8_t i = 0; i < HealthReport::kNumFeeds; i++) {
        if (!settings.feeds_enabled || !settings.feed_is_active[i]) report.feeds[i] = HealthReport::kFeedOff;
    }
    report.remote_id_rx = GetRemoteIDService(settings.remote_id_rx_enabled, kRemoteIDReceiving);
    report.remote_id_tx = GetRemoteIDService(settings.remote_id_tx_enabled, kRemoteIDTransmitting);
    report.bluetooth = GetBluetoothService();

    if (!bsp.has_subg) {
        report.subg = HealthReport::kNotFitted;
    } else if (settings.subg_enabled == SettingsManager::EnableState::kEnableStateDisabled ||
               !settings.subg_rx_enabled) {
        report.subg = HealthReport::kOff;
    } else if (!adsbee.SubGRadioIsEnabled()) {
        report.subg = HealthReport::kFailed;  // Turned off because it didn't start.
    }
    report.subg_mode = settings.subg_mode;

    if (gnss->IsActive()) {
        report.gnss = gnss->HasValidFix()                ? HealthReport::kGNSSFix
                      : gnss->fix().utc_timestamp_ms != 0 ? HealthReport::kGNSSNoFix
                                                          : HealthReport::kGNSSNoData;
    }
    if (adsbee.rx_position_available) report.time_flags |= HealthReport::kTimeFlagPosition;
    if (adsbee.sync_pulse_service.IsSynced(SyncPulseService::kSubscriberESP32)) {
        report.time_flags |= HealthReport::kTimeFlagESP32;
    }
    if (adsbee.sync_pulse_service.IsSynced(SyncPulseService::kSubscriberCC1312)) {
        report.time_flags |= HealthReport::kTimeFlagSubG;
    }
    if (gnss->pps_clock().IsFresh(time_us_32())) report.time_flags |= HealthReport::kTimeFlagPPS;

    report.aircraft = adsbee.aircraft_dictionary.GetNumAircraft();
    for (const auto& [uid, aircraft] : adsbee.aircraft_dictionary.dict) {
        report.aircraft_with_position += std::visit(
            [](const auto& a) { return a.HasBitFlag(std::decay_t<decltype(a)>::kBitFlagPositionValid); }, aircraft);
    }
    return report;
}
