#include "settings_migration.hh"

#include <cstring>  // memcpy
#include <new>      // placement new

#include "geo_utils.hh"  // FloatDegToAWB

// The migration chain must end at the live version. When kSettingsVersion is bumped, freeze v23 and extend the chain
// (see settings_migration.hh).
static_assert(kSettingsVersion == 23, "kSettingsVersion changed: freeze the previous layout and add a migration step.");
static_assert(sizeof(settings_v12::Settings) == 1088 && sizeof(settings_v14::Settings) == 1140 &&
                  sizeof(settings_v15::Settings) == 1144 && sizeof(settings_v17::Settings) == 1340 &&
                  sizeof(settings_v18::Settings) == 1340 && sizeof(settings_v19::Settings) == 1792 &&
                  sizeof(settings_v20::Settings) == 1964 && sizeof(settings_v21::Settings) == 1964 &&
                  sizeof(settings_v22::Settings) == 2044,
              "A frozen settings snapshot changed size. Frozen snapshots must never be edited.");

static_assert(sizeof(settings_v21::CoreNetworkSettings) == sizeof(settings_v22::CoreNetworkSettings) &&
                  sizeof(settings_v21::RxPosition) == sizeof(settings_v22::RxPosition) &&
                  sizeof(settings_v21::WiFiNetwork) == sizeof(settings_v22::WiFiNetwork) &&
                  sizeof(settings_v21::MQTTBroker) == sizeof(settings_v22::MQTTBroker) &&
                  sizeof(settings_v21::IPv4Config) == sizeof(settings_v22::IPv4Config) &&
                  sizeof(settings_v21::IPv6Config) == sizeof(settings_v22::IPv6Config),
              "v21 -> v22 nested layouts changed; the block copies are no longer valid.");

static_assert(sizeof(settings_v22::CoreNetworkSettings) == sizeof(SettingsManager::Settings::CoreNetworkSettings) &&
                  sizeof(settings_v22::RxPosition) == sizeof(SettingsManager::RxPosition) &&
                  sizeof(settings_v22::WiFiNetwork) == sizeof(SettingsManager::Settings::WiFiNetwork) &&
                  sizeof(settings_v22::MQTTBroker) == sizeof(SettingsManager::Settings::MQTTBroker) &&
                  sizeof(settings_v22::IPv4Config) == sizeof(IPv4Config) &&
                  sizeof(settings_v22::IPv6Config) == sizeof(IPv6Config),
              "v22 nested layouts diverged from live; the v22 -> v23 block copy is no longer valid.");

// The frozen nested layouts must stay byte-identical to the live ones for the raw copies below to be valid. If a future
// version changes CoreNetworkSettings or RxPosition, these fire and the migration steps must switch to field-by-field
// copies for those members.
static_assert(sizeof(settings_v19::CoreNetworkSettings) == sizeof(SettingsManager::Settings::CoreNetworkSettings),
              "v19 CoreNetworkSettings layout diverged from live; migration copy is no longer valid.");
static_assert(sizeof(settings_v19::RxPosition) == sizeof(SettingsManager::RxPosition),
              "v19 RxPosition layout diverged from live; migration copy is no longer valid.");
static_assert(sizeof(settings_v19::WiFiNetwork) == sizeof(SettingsManager::Settings::WiFiNetwork),
              "v19 WiFiNetwork layout diverged from live; migration copy is no longer valid.");
static_assert(sizeof(settings_v19::MQTTBroker) == sizeof(SettingsManager::Settings::MQTTBroker) &&
                  offsetof(settings_v19::MQTTBroker, transport) ==
                      offsetof(SettingsManager::Settings::MQTTBroker, transport) &&
                  offsetof(settings_v19::MQTTBroker, websocket_path) ==
                      offsetof(SettingsManager::Settings::MQTTBroker, websocket_path),
              "v19 MQTTBroker layout diverged from live; migration copy is no longer valid.");
static_assert(sizeof(settings_v18::CoreNetworkSettings) == sizeof(SettingsManager::Settings::CoreNetworkSettings),
              "v18 CoreNetworkSettings layout diverged from live; migration copy is no longer valid.");
static_assert(sizeof(settings_v18::RxPosition) == sizeof(SettingsManager::RxPosition),
              "v18 RxPosition layout diverged from live; migration copy is no longer valid.");
static_assert(sizeof(settings_v18::WiFiNetwork) == sizeof(SettingsManager::Settings::WiFiNetwork),
              "v18 WiFiNetwork layout diverged from live; migration copy is no longer valid.");
static_assert(sizeof(settings_v17::CoreNetworkSettings) == sizeof(SettingsManager::Settings::CoreNetworkSettings),
              "v17 CoreNetworkSettings layout diverged from live; migration copy is no longer valid.");
static_assert(sizeof(settings_v17::RxPosition) == sizeof(SettingsManager::RxPosition),
              "v17 RxPosition layout diverged from live; migration copy is no longer valid.");
static_assert(sizeof(settings_v17::WiFiNetwork) == sizeof(SettingsManager::Settings::WiFiNetwork),
              "v17 WiFiNetwork layout diverged from live; migration copy is no longer valid.");
static_assert(sizeof(settings_v15::CoreNetworkSettings) == sizeof(settings_v17::CoreNetworkSettings),
              "v15 -> v17 CoreNetworkSettings layout changed; migration copy is no longer valid.");
static_assert(sizeof(settings_v15::RxPosition) == sizeof(settings_v17::RxPosition),
              "v15 -> v17 RxPosition layout changed; migration copy is no longer valid.");
static_assert(sizeof(settings_v14::CoreNetworkSettings) == sizeof(settings_v15::CoreNetworkSettings),
              "v14 -> v15 CoreNetworkSettings layout changed; migration copy is no longer valid.");
static_assert(sizeof(settings_v14::RxPosition) == sizeof(settings_v15::RxPosition),
              "v14 -> v15 RxPosition layout changed; migration copy is no longer valid.");
static_assert(sizeof(settings_v12::CoreNetworkSettings) == sizeof(settings_v14::CoreNetworkSettings),
              "v12 -> v14 CoreNetworkSettings layout changed; migration copy is no longer valid.");
static_assert(sizeof(settings_v12::RxPosition) == sizeof(settings_v14::RxPosition),
              "v12 -> v14 RxPosition layout changed; migration copy is no longer valid.");

void SettingsMigrator::MigrateV12ToV14(const settings_v12::Settings& in, settings_v14::Settings& out) {
    out = settings_v14::Settings{};
    out.settings_version = 14;

    memcpy(&out.core_network_settings, &in.core_network_settings, sizeof(in.core_network_settings));

    out.r1090_rx_enabled = in.r1090_rx_enabled;
    out.tl_offset_mv = in.tl_offset_mv;
    out.r1090_bias_tee_enabled = in.r1090_bias_tee_enabled;
    out.watchdog_timeout_sec = in.watchdog_timeout_sec;
    out.led_enabled = true;  // New in v14; match the live default.
    // gnss_enabled/gnss_receiver_type/gnss_notify are new in v14; zero-init above matches their defaults (off, none).

    out.log_level = in.log_level;
    for (uint16_t i = 0; i < settings_v14::kNumSerialInterfaces; i++) {
        out.reporting_protocols[i] = in.reporting_protocols[i];
        out.baud_rates[i] = in.baud_rates[i];
    }

    out.subg_enabled = in.subg_enabled;
    out.subg_rx_enabled = in.subg_rx_enabled;
    out.subg_bias_tee_enabled = in.subg_bias_tee_enabled;
    out.subg_mode = in.subg_mode;

    // Remote ID receive settings are new in v14 (added in the unshipped v13). Match the live defaults: off, all
    // transports selected.
    out.remote_id_rx_enabled = false;
    out.remote_id_transports = SettingsManager::kRemoteIDTransportBLE4 | SettingsManager::kRemoteIDTransportBLE5Long |
                               SettingsManager::kRemoteIDTransportWiFiBeacon;

    // Remote ID transmit settings are new in v14; left at their defaults (disabled, all transports, empty identity)
    // via the `settings_v14::Settings{}` zero-init above -- match the live defaults explicitly since this frozen
    // struct has no constructor to apply them.
    out.remote_id_tx_transports = SettingsManager::kRemoteIDTransportBLE4 |
                                  SettingsManager::kRemoteIDTransportBLE5Long |
                                  SettingsManager::kRemoteIDTransportWiFiBeacon;
    out.remote_id_tx_uas_id_type = 1;
    out.remote_id_tx_ua_type = 2;

    memcpy(out.feed_uris, in.feed_uris, sizeof(in.feed_uris));
    memcpy(out.feed_ports, in.feed_ports, sizeof(in.feed_ports));
    memcpy(out.feed_is_active, in.feed_is_active, sizeof(in.feed_is_active));
    memcpy(out.feed_protocols, in.feed_protocols, sizeof(in.feed_protocols));
    memcpy(out.feed_receiver_ids, in.feed_receiver_ids, sizeof(in.feed_receiver_ids));

    out.mavlink_system_id = in.mavlink_system_id;
    out.mavlink_component_id = in.mavlink_component_id;

    memcpy(&out.rx_position, &in.rx_position, sizeof(in.rx_position));
}

void SettingsMigrator::MigrateV14ToV15(const settings_v14::Settings& in, settings_v15::Settings& out) {
    out = settings_v15::Settings{};
    out.settings_version = 15;
    out.feeds_enabled = true;  // New in v15: enabled, so active feeds keep running.

    memcpy(&out.core_network_settings, &in.core_network_settings, sizeof(in.core_network_settings));

    out.r1090_rx_enabled = in.r1090_rx_enabled;
    out.tl_offset_mv = in.tl_offset_mv;
    out.r1090_bias_tee_enabled = in.r1090_bias_tee_enabled;
    out.watchdog_timeout_sec = in.watchdog_timeout_sec;
    out.led_enabled = in.led_enabled;
    out.gnss_enabled = in.gnss_enabled;
    out.gnss_receiver_type = in.gnss_receiver_type;
    out.gnss_notify = in.gnss_notify;

    out.log_level = in.log_level;
    for (uint16_t i = 0; i < SettingsManager::SerialInterface::kNumSerialInterfaces; i++) {
        out.reporting_protocols[i] = in.reporting_protocols[i];
        out.baud_rates[i] = in.baud_rates[i];
    }

    out.subg_enabled = in.subg_enabled;
    out.subg_rx_enabled = in.subg_rx_enabled;
    out.subg_bias_tee_enabled = in.subg_bias_tee_enabled;
    out.subg_mode = in.subg_mode;

    out.remote_id_rx_enabled = in.remote_id_rx_enabled;
    out.remote_id_transports = in.remote_id_transports;

    out.remote_id_tx_enabled = in.remote_id_tx_enabled;
    out.remote_id_tx_transports = in.remote_id_tx_transports;
    out.remote_id_tx_uas_id_type = in.remote_id_tx_uas_id_type;
    out.remote_id_tx_ua_type = in.remote_id_tx_ua_type;
    memcpy(out.remote_id_tx_uas_id, in.remote_id_tx_uas_id, sizeof(in.remote_id_tx_uas_id));
    memcpy(out.remote_id_tx_operator_id, in.remote_id_tx_operator_id, sizeof(in.remote_id_tx_operator_id));

    memcpy(out.feed_uris, in.feed_uris, sizeof(in.feed_uris));
    memcpy(out.feed_ports, in.feed_ports, sizeof(in.feed_ports));
    memcpy(out.feed_is_active, in.feed_is_active, sizeof(in.feed_is_active));
    for (uint16_t i = 0; i < SettingsManager::Settings::kMaxNumFeeds; i++) {
        out.feed_protocols[i] = in.feed_protocols[i];
    }
    memcpy(out.feed_receiver_ids, in.feed_receiver_ids, sizeof(in.feed_receiver_ids));

    out.mavlink_system_id = in.mavlink_system_id;
    out.mavlink_component_id = in.mavlink_component_id;

    memcpy(&out.rx_position, &in.rx_position, sizeof(in.rx_position));
}

void SettingsMigrator::MigrateV15ToV17(const settings_v15::Settings& in, settings_v17::Settings& out) {
    out = settings_v17::Settings{};  // Extra WiFi station networks (new in v17) start empty.
    out.settings_version = 17;

    memcpy(&out.core_network_settings, &in.core_network_settings, sizeof(in.core_network_settings));

    out.r1090_rx_enabled = in.r1090_rx_enabled;
    out.tl_offset_mv = in.tl_offset_mv;
    out.r1090_bias_tee_enabled = in.r1090_bias_tee_enabled;
    out.watchdog_timeout_sec = in.watchdog_timeout_sec;
    out.led_enabled = in.led_enabled;
    out.feeds_enabled = in.feeds_enabled;
    out.gnss_enabled = in.gnss_enabled;
    out.gnss_receiver_type = in.gnss_receiver_type;
    out.gnss_notify = in.gnss_notify;

    out.log_level = in.log_level;
    for (uint16_t i = 0; i < settings_v17::kNumSerialInterfaces; i++) {
        out.reporting_protocols[i] = in.reporting_protocols[i];
        out.baud_rates[i] = in.baud_rates[i];
    }

    out.subg_enabled = in.subg_enabled;
    out.subg_rx_enabled = in.subg_rx_enabled;
    out.subg_bias_tee_enabled = in.subg_bias_tee_enabled;
    out.subg_mode = in.subg_mode;

    out.remote_id_rx_enabled = in.remote_id_rx_enabled;
    out.remote_id_transports = in.remote_id_transports;

    out.remote_id_tx_enabled = in.remote_id_tx_enabled;
    out.remote_id_tx_transports = in.remote_id_tx_transports;
    out.remote_id_tx_uas_id_type = in.remote_id_tx_uas_id_type;
    out.remote_id_tx_ua_type = in.remote_id_tx_ua_type;
    memcpy(out.remote_id_tx_uas_id, in.remote_id_tx_uas_id, sizeof(in.remote_id_tx_uas_id));
    memcpy(out.remote_id_tx_operator_id, in.remote_id_tx_operator_id, sizeof(in.remote_id_tx_operator_id));

    memcpy(out.feed_uris, in.feed_uris, sizeof(in.feed_uris));
    memcpy(out.feed_ports, in.feed_ports, sizeof(in.feed_ports));
    memcpy(out.feed_is_active, in.feed_is_active, sizeof(in.feed_is_active));
    for (uint16_t i = 0; i < settings_v17::kMaxNumFeeds; i++) {
        out.feed_protocols[i] = in.feed_protocols[i];
    }
    memcpy(out.feed_receiver_ids, in.feed_receiver_ids, sizeof(in.feed_receiver_ids));

    out.mavlink_system_id = in.mavlink_system_id;
    out.mavlink_component_id = in.mavlink_component_id;

    memcpy(&out.rx_position, &in.rx_position, sizeof(in.rx_position));
    out.ip_mode = 1;  // New in v17 (added in the unshipped v16): IPv4 + IPv6 (kIPModeDual).
}

void SettingsMigrator::MigrateV17ToV18(const settings_v17::Settings& in, settings_v18::Settings& out) {
    // v18 only added auto_update_enabled in v17's tail padding: same bytes, with automatic updates off.
    memset(&out, 0, sizeof(out));
    memcpy(&out, &in, sizeof(in));
    out.settings_version = 18;
    out.auto_update_enabled = false;
}

void SettingsMigrator::MigrateV18ToV19(const settings_v18::Settings& in, settings_v19::Settings& out) {
    // Fields new in v19 take the v19 defaults: the distance and altitude filters and swarm reporting stay off, feeds
    // keep the TCP transport, no MQTT broker is set, and the ASTERIX SAC/SIC (0, 0), NTP server (pool.ntp.org) and
    // swarm server (adsbee.aero) take their defaults.
    out = settings_v19::Settings{};
    out.settings_version = 19;

    memcpy(&out.core_network_settings, &in.core_network_settings, sizeof(in.core_network_settings));

    out.r1090_rx_enabled = in.r1090_rx_enabled;
    out.tl_offset_mv = in.tl_offset_mv;
    out.r1090_bias_tee_enabled = in.r1090_bias_tee_enabled;
    out.watchdog_timeout_sec = in.watchdog_timeout_sec;
    out.led_enabled = in.led_enabled;
    out.feeds_enabled = in.feeds_enabled;
    out.gnss_enabled = in.gnss_enabled;
    out.gnss_receiver_type = in.gnss_receiver_type;
    out.gnss_notify = in.gnss_notify;

    out.log_level = in.log_level;
    for (uint16_t i = 0; i < settings_v19::kNumSerialInterfaces; i++) {
        out.reporting_protocols[i] = in.reporting_protocols[i];
        out.baud_rates[i] = in.baud_rates[i];
    }

    out.subg_enabled = in.subg_enabled;
    out.subg_rx_enabled = in.subg_rx_enabled;
    out.subg_bias_tee_enabled = in.subg_bias_tee_enabled;
    out.subg_mode = in.subg_mode;

    out.remote_id_rx_enabled = in.remote_id_rx_enabled;
    out.remote_id_transports = in.remote_id_transports;

    out.remote_id_tx_enabled = in.remote_id_tx_enabled;
    out.remote_id_tx_transports = in.remote_id_tx_transports;
    out.remote_id_tx_uas_id_type = in.remote_id_tx_uas_id_type;
    out.remote_id_tx_ua_type = in.remote_id_tx_ua_type;
    memcpy(out.remote_id_tx_uas_id, in.remote_id_tx_uas_id, sizeof(in.remote_id_tx_uas_id));
    memcpy(out.remote_id_tx_operator_id, in.remote_id_tx_operator_id, sizeof(in.remote_id_tx_operator_id));

    memcpy(out.feed_uris, in.feed_uris, sizeof(in.feed_uris));
    memcpy(out.feed_ports, in.feed_ports, sizeof(in.feed_ports));
    memcpy(out.feed_is_active, in.feed_is_active, sizeof(in.feed_is_active));
    memcpy(out.feed_protocols, in.feed_protocols, sizeof(in.feed_protocols));
    memcpy(out.feed_receiver_ids, in.feed_receiver_ids, sizeof(in.feed_receiver_ids));

    out.mavlink_system_id = in.mavlink_system_id;
    out.mavlink_component_id = in.mavlink_component_id;

    memcpy(&out.rx_position, &in.rx_position, sizeof(in.rx_position));
    out.ip_mode = in.ip_mode;
    memcpy(out.wifi_sta_extra_networks, in.wifi_sta_extra_networks, sizeof(in.wifi_sta_extra_networks));
    out.auto_update_enabled = in.auto_update_enabled;

    out.filter_distance_deci_nm = 1000;  // 100.0 nm.
    out.mqtt_broker.port = 1883;
    strncpy(out.ntp_server, "pool.ntp.org", settings_v19::kNTPServerMaxLen);
    out.filter_altitude_b_ft = 10000;
    strncpy(out.swarm_server, "https://adsbee.aero", settings_v19::kSwarmServerMaxLen);
}

void SettingsMigrator::MigrateV19ToV20(const settings_v19::Settings& in, settings_v20::Settings& out) {
    // Ethernet and WiFi station IPv4 and IPv6 (new in v20) are all zeros: DHCP and AUTO.
    memset(&out, 0, sizeof(out));
    out.settings_version = 20;

    memcpy(&out.core_network_settings, &in.core_network_settings, sizeof(in.core_network_settings));

    out.r1090_rx_enabled = in.r1090_rx_enabled;
    out.tl_offset_mv = in.tl_offset_mv;
    out.r1090_bias_tee_enabled = in.r1090_bias_tee_enabled;
    out.watchdog_timeout_sec = in.watchdog_timeout_sec;
    out.led_enabled = in.led_enabled;
    out.feeds_enabled = in.feeds_enabled;
    out.gnss_enabled = in.gnss_enabled;
    out.gnss_receiver_type = in.gnss_receiver_type;
    out.gnss_notify = in.gnss_notify;

    out.log_level = in.log_level;
    for (uint16_t i = 0; i < settings_v20::kNumSerialInterfaces; i++) {
        out.reporting_protocols[i] = in.reporting_protocols[i];
        out.baud_rates[i] = in.baud_rates[i];
    }

    out.subg_enabled = in.subg_enabled;
    out.subg_rx_enabled = in.subg_rx_enabled;
    out.subg_bias_tee_enabled = in.subg_bias_tee_enabled;
    out.subg_mode = in.subg_mode;

    out.remote_id_rx_enabled = in.remote_id_rx_enabled;
    out.remote_id_transports = in.remote_id_transports;

    out.remote_id_tx_enabled = in.remote_id_tx_enabled;
    out.remote_id_tx_transports = in.remote_id_tx_transports;
    out.remote_id_tx_uas_id_type = in.remote_id_tx_uas_id_type;
    out.remote_id_tx_ua_type = in.remote_id_tx_ua_type;
    memcpy(out.remote_id_tx_uas_id, in.remote_id_tx_uas_id, sizeof(in.remote_id_tx_uas_id));
    memcpy(out.remote_id_tx_operator_id, in.remote_id_tx_operator_id, sizeof(in.remote_id_tx_operator_id));

    memcpy(out.feed_uris, in.feed_uris, sizeof(in.feed_uris));
    memcpy(out.feed_ports, in.feed_ports, sizeof(in.feed_ports));
    memcpy(out.feed_is_active, in.feed_is_active, sizeof(in.feed_is_active));
    for (uint16_t i = 0; i < settings_v20::kMaxNumFeeds; i++) {
        out.feed_protocols[i] = in.feed_protocols[i];
    }
    memcpy(out.feed_receiver_ids, in.feed_receiver_ids, sizeof(in.feed_receiver_ids));

    out.mavlink_system_id = in.mavlink_system_id;
    out.mavlink_component_id = in.mavlink_component_id;

    memcpy(&out.rx_position, &in.rx_position, sizeof(in.rx_position));
    out.ip_mode = in.ip_mode;
    memcpy(out.wifi_sta_extra_networks, in.wifi_sta_extra_networks, sizeof(in.wifi_sta_extra_networks));
    out.auto_update_enabled = in.auto_update_enabled;
    out.filter_distance_enabled = in.filter_distance_enabled;
    out.filter_distance_deci_nm = in.filter_distance_deci_nm;
    for (uint16_t i = 0; i < settings_v20::kMaxNumFeeds; i++) {
        out.feed_transports[i] = in.feed_transports[i];
    }
    memcpy(&out.mqtt_broker, &in.mqtt_broker, sizeof(in.mqtt_broker));
    out.asterix_sac = in.asterix_sac;
    out.asterix_sic = in.asterix_sic;
    memcpy(out.ntp_server, in.ntp_server, sizeof(in.ntp_server));
    out.filter_altitude_mode = in.filter_altitude_mode;
    out.filter_altitude_a_ft = in.filter_altitude_a_ft;
    out.filter_altitude_b_ft = in.filter_altitude_b_ft;
    out.swarm_enabled = in.swarm_enabled;
    memcpy(out.swarm_server, in.swarm_server, sizeof(in.swarm_server));
    memcpy(out.swarm_token, in.swarm_token, sizeof(in.swarm_token));
}

void SettingsMigrator::MigrateV20ToV21(const settings_v20::Settings& in, settings_v21::Settings& out) {
    // v21 added ble_output_mode in v20's tail padding (Bluetooth output off), holds the receiver latitude and longitude
    // as AWB instead of float degrees, in the same bytes, and raised the GNSS UART default baud rate.
    static_assert(sizeof(in) == sizeof(out), "v21 must keep v20's size: ble_output_mode sits in its tail padding.");
    static_assert(offsetof(settings_v20::Settings, rx_position) == offsetof(settings_v21::Settings, rx_position),
                  "v21 must keep v20's RxPosition offset.");
    memcpy(static_cast<void*>(&out), &in, sizeof(in));
    out.settings_version = 21;
    out.ble_output_mode = 0;  // kBLEOutputOff.
    out.rx_position.latitude_awb = FloatDegToAWB(in.rx_position.latitude_deg);
    out.rx_position.longitude_awb = FloatDegToAWB(in.rx_position.longitude_deg);
    // The GNSS UART default went up from 9600. A MAX-M10 (commanded to this rate) at 9600 only had it as the default.
    if (in.gnss_receiver_type == SettingsManager::kGNSSReceiverUBXMIA &&
        in.baud_rates[SettingsManager::kGNSSUART] == SettingsManager::Settings::kOldDefaultGNSSUARTBaudrate) {
        out.baud_rates[SettingsManager::kGNSSUART] = SettingsManager::Settings::kDefaultGNSSUARTBaudrate;
    }
}

void SettingsMigrator::MigrateV21ToV22(const settings_v21::Settings& in, settings_v22::Settings& out) {
    // v22 holds each feed's 16-byte UUID where v21 held its 8-byte receiver ID. Fields before them keep their offsets;
    // fields after them moved by the same amount, so both runs are block copies.
    constexpr size_t kHeadLen = offsetof(settings_v21::Settings, feed_receiver_ids);
    constexpr size_t kTailStart = offsetof(settings_v21::Settings, mavlink_system_id);
    constexpr size_t kOutTailStart = offsetof(settings_v22::Settings, mavlink_system_id);
    static_assert(offsetof(settings_v22::Settings, feed_uuids) == kHeadLen,
                  "v22 must keep v21's layout before the feed IDs.");
    static_assert(sizeof(out) - kOutTailStart == sizeof(in) - kTailStart && kOutTailStart % 4 == kTailStart % 4,
                  "v22 must keep v21's layout after the feed IDs.");
    memcpy(static_cast<void*>(&out), &in, kHeadLen);
    memcpy(reinterpret_cast<uint8_t*>(&out) + kOutTailStart, reinterpret_cast<const uint8_t*>(&in) + kTailStart,
           sizeof(in) - kTailStart);
    out.settings_version = 22;
    // Each receiver ID becomes the UUID the feed already sent for it (Beast 0xE4), so aggregators keep the receiver's
    // identity.
    for (uint16_t i = 0; i < settings_v21::kMaxNumFeeds; i++) {
        UUID::FromReceiverID(in.feed_receiver_ids[i], out.feed_uuids[i]);
    }
}

void SettingsMigrator::MigrateV22ToV23(const settings_v22::Settings& in, SettingsManager::Settings& out) {
    // v23 appended uat_strict_timing: v22's bytes, then the default.
    static_assert(offsetof(SettingsManager::Settings, uat_strict_timing) == sizeof(in),
                  "v23 must keep v22's layout and append uat_strict_timing.");
    new (&out) SettingsManager::Settings();  // In place: a temporary would take another struct of stack.
    memcpy(static_cast<void*>(&out), &in, sizeof(in));
    out.settings_version = kSettingsVersion;
}

bool SettingsMigrator::Migrate(const uint8_t* blob, uint16_t blob_len, uint32_t from_version,
                               SettingsManager::Settings& out) {
    // Each case enters the chain at its own version and runs the remaining steps to the current version. The chain only
    // has shipped versions (12, 14, 15, 17, 18, 19, 20, 21, 22), so a step can span an unshipped one.
    // v14 and v15 are no longer needed once v17 exists, so v19 shares their stack space; v17 and v18 are no longer
    // needed once v19 exists, so v20 shares theirs, and v22 shares v20's once v21 exists.
    union {
        struct {
            settings_v14::Settings v14;
            settings_v15::Settings v15;
        } early;
        settings_v19::Settings v19;
        settings_v21::Settings v21;
    } snapshots;
    union {
        struct {
            settings_v17::Settings v17;
            settings_v18::Settings v18;
        } mid;
        settings_v20::Settings v20;
        settings_v22::Settings v22;
    } later;
    settings_v14::Settings& v14 = snapshots.early.v14;
    settings_v15::Settings& v15 = snapshots.early.v15;
    settings_v19::Settings& v19 = snapshots.v19;
    settings_v17::Settings& v17 = later.mid.v17;
    settings_v18::Settings& v18 = later.mid.v18;
    settings_v20::Settings& v20 = later.v20;
    settings_v21::Settings& v21 = snapshots.v21;  // v19 is no longer needed once v20 exists.
    settings_v22::Settings& v22 = later.v22;

    switch (from_version) {
        case 12: {
            if (blob_len < sizeof(settings_v12::Settings)) {
                return false;  // Stored blob too short to be a valid v12 struct.
            }
            // Copy into a properly-aligned local rather than reinterpret_cast'ing the (possibly-unaligned) blob.
            settings_v12::Settings v12;
            memcpy(&v12, blob, sizeof(v12));
            MigrateV12ToV14(v12, v14);
            MigrateV14ToV15(v14, v15);
            break;
        }
        case 14: {
            if (blob_len < sizeof(settings_v14::Settings)) {
                return false;
            }
            memcpy(&v14, blob, sizeof(v14));
            MigrateV14ToV15(v14, v15);
            break;
        }
        case 15: {
            if (blob_len < sizeof(settings_v15::Settings)) {
                return false;
            }
            memcpy(&v15, blob, sizeof(v15));
            break;
        }
        case 17: {
            if (blob_len < sizeof(settings_v17::Settings)) {
                return false;
            }
            memcpy(&v17, blob, sizeof(v17));
            MigrateV17ToV18(v17, v18);
            MigrateV18ToV19(v18, v19);
            MigrateV19ToV20(v19, v20);
            MigrateV20ToV21(v20, v21);
            MigrateV21ToV22(v21, v22);
            MigrateV22ToV23(v22, out);
            return true;
        }
        case 18: {
            if (blob_len < sizeof(settings_v18::Settings)) {
                return false;
            }
            memcpy(&v18, blob, sizeof(v18));
            MigrateV18ToV19(v18, v19);
            MigrateV19ToV20(v19, v20);
            MigrateV20ToV21(v20, v21);
            MigrateV21ToV22(v21, v22);
            MigrateV22ToV23(v22, out);
            return true;
        }
        case 19: {
            if (blob_len < sizeof(settings_v19::Settings)) {
                return false;
            }
            memcpy(&v19, blob, sizeof(v19));
            MigrateV19ToV20(v19, v20);
            MigrateV20ToV21(v20, v21);
            MigrateV21ToV22(v21, v22);
            MigrateV22ToV23(v22, out);
            return true;
        }
        case 20: {
            if (blob_len < sizeof(settings_v20::Settings)) {
                return false;
            }
            memcpy(&v20, blob, sizeof(v20));
            MigrateV20ToV21(v20, v21);
            MigrateV21ToV22(v21, v22);
            MigrateV22ToV23(v22, out);
            return true;
        }
        case 21: {
            if (blob_len < sizeof(settings_v21::Settings)) {
                return false;
            }
            memcpy(&v21, blob, sizeof(v21));
            MigrateV21ToV22(v21, v22);
            MigrateV22ToV23(v22, out);
            return true;
        }
        case 22: {
            if (blob_len < sizeof(settings_v22::Settings)) {
                return false;
            }
            memcpy(&v22, blob, sizeof(v22));
            MigrateV22ToV23(v22, out);
            return true;
        }
        default:
            // Older than kOldestMigratableVersion, never shipped (13, 16), unknown, or already current.
            return false;
    }

    MigrateV15ToV17(v15, v17);  // Last read of v14/v15: v19 may overwrite them from here on.
    MigrateV17ToV18(v17, v18);
    MigrateV18ToV19(v18, v19);
    MigrateV19ToV20(v19, v20);
    MigrateV20ToV21(v20, v21);
    MigrateV21ToV22(v21, v22);
    MigrateV22ToV23(v22, out);  // Final step: v22 is the newest frozen version, so this lands on the live struct.
    return true;
}
