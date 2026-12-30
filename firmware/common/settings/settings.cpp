#include "settings.hh"

#ifdef ON_PICO
#include "adsbee.hh"
#endif
#include "comms.hh"
#include "geo_utils.hh"
#include "remote_id_guard.hh"

// A bool loaded from raw flash can hold any byte, and reading one that isn't 0 or 1 is undefined behavior. Check the
// raw byte and rewrite nonzero values as true.
static bool SanitizeBool(bool& value, const char* name, int index = -1) {
    uint8_t raw;
    memcpy(&raw, &value, sizeof(raw));
    if (raw <= 1) {
        return false;
    }
    if (index >= 0) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "%s[%d] has non-boolean value %u, resetting to true.", name, index,
                      raw);
    } else {
        CONSOLE_ERROR("SettingsManager::Sanitize", "%s has non-boolean value %u, resetting to true.", name, raw);
    }
    const uint8_t one = 1;
    memcpy(&value, &one, sizeof(one));
    return true;
}

// Forces NUL termination of a fixed-size char array, so %s formatting and strlen() stay inside the field.
static bool SanitizeString(char* str, size_t size, const char* name, int index = -1) {
    if (memchr(str, '\0', size) != nullptr) {
        return false;
    }
    if (index >= 0) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "%s[%d] is not NUL-terminated, truncating.", name, index);
    } else {
        CONSOLE_ERROR("SettingsManager::Sanitize", "%s is not NUL-terminated, truncating.", name);
    }
    str[size - 1] = '\0';
    return true;
}

bool SettingsManager::ProtocolInUse(const Settings& settings, ReportingProtocol protocol) {
    for (uint16_t i = 0; i < SerialInterface::kNumSerialInterfaces; i++) {
        if (settings.reporting_protocols[i] == protocol) {
            return true;
        }
    }
    if (!settings.feeds_enabled) {
        return false;
    }
    for (uint16_t i = 0; i < Settings::kMaxNumFeeds; i++) {
        if (settings.feed_is_active[i] && settings.feed_protocols[i] == protocol) {
            return true;
        }
    }
    return false;
}

bool SettingsManager::Sanitize() {
    bool changed = false;

    // Keep a valid CoreNetworkSettings CRC valid after fix-ups, so the block can be restored after a failed migration.
    Settings::CoreNetworkSettings& cns = settings.core_network_settings;
    bool cns_was_valid = cns.IsValid();
    bool cns_changed = false;
    cns_changed |= SanitizeBool(cns.esp32_enabled, "esp32_enabled");
    cns_changed |= SanitizeBool(cns.wifi_ap_enabled, "wifi_ap_enabled");
    cns_changed |= SanitizeBool(cns.wifi_sta_enabled, "wifi_sta_enabled");
    cns_changed |= SanitizeBool(cns.ethernet_enabled, "ethernet_enabled");
    cns_changed |= SanitizeString(cns.hostname, sizeof(cns.hostname), "hostname");
    cns_changed |= SanitizeString(cns.wifi_ap_ssid, sizeof(cns.wifi_ap_ssid), "wifi_ap_ssid");
    cns_changed |= SanitizeString(cns.wifi_ap_password, sizeof(cns.wifi_ap_password), "wifi_ap_password");
    cns_changed |= SanitizeString(cns.wifi_sta_ssid, sizeof(cns.wifi_sta_ssid), "wifi_sta_ssid");
    cns_changed |= SanitizeString(cns.wifi_sta_password, sizeof(cns.wifi_sta_password), "wifi_sta_password");
    if (cns_changed) {
        if (cns_was_valid) {
            cns.UpdateCRC32();
        }
        changed = true;
    }

    changed |= SanitizeBool(settings.r1090_rx_enabled, "r1090_rx_enabled");
    changed |= SanitizeBool(settings.r1090_bias_tee_enabled, "r1090_bias_tee_enabled");
    changed |= SanitizeBool(settings.led_enabled, "led_enabled");
    changed |= SanitizeBool(settings.feeds_enabled, "feeds_enabled");
    changed |= SanitizeBool(settings.gnss_enabled, "gnss_enabled");
    changed |= SanitizeBool(settings.gnss_notify, "gnss_notify");
    changed |= SanitizeBool(settings.subg_rx_enabled, "subg_rx_enabled");
    changed |= SanitizeBool(settings.subg_bias_tee_enabled, "subg_bias_tee_enabled");
    changed |= SanitizeBool(settings.remote_id_rx_enabled, "remote_id_rx_enabled");
    changed |= SanitizeBool(settings.remote_id_tx_enabled, "remote_id_tx_enabled");
    changed |= SanitizeBool(settings.auto_update_enabled, "auto_update_enabled");
    changed |= SanitizeBool(settings.filter_distance_enabled, "filter_distance_enabled");
    changed |= SanitizeString(settings.remote_id_tx_uas_id, sizeof(settings.remote_id_tx_uas_id), "remote_id_tx_uas_id");
    changed |= SanitizeString(settings.remote_id_tx_operator_id, sizeof(settings.remote_id_tx_operator_id),
                              "remote_id_tx_operator_id");
    for (uint16_t i = 0; i < Settings::kMaxNumFeeds; i++) {
        changed |= SanitizeBool(settings.feed_is_active[i], "feed_is_active", i);
        changed |= SanitizeString(settings.feed_uris[i], sizeof(settings.feed_uris[i]), "feed_uris", i);
    }
    for (uint16_t i = 0; i < Settings::kMaxNumFeeds; i++) {
        if (settings.feed_transports[i] >= kNumFeedTransports) {
            CONSOLE_ERROR("SettingsManager::Sanitize", "feed_transports[%u]=%u out of range, resetting to TCP.", i,
                          settings.feed_transports[i]);
            settings.feed_transports[i] = kFeedTransportTCP;
            changed = true;
        }
    }
    Settings::MQTTBroker& mqtt = settings.mqtt_broker;
    changed |= SanitizeString(mqtt.host, sizeof(mqtt.host), "mqtt_broker.host");
    changed |= SanitizeBool(mqtt.tls, "mqtt_broker.tls");
    changed |= SanitizeString(mqtt.username, sizeof(mqtt.username), "mqtt_broker.username");
    changed |= SanitizeString(mqtt.password, sizeof(mqtt.password), "mqtt_broker.password");
    changed |= SanitizeString(mqtt.topic_prefix, sizeof(mqtt.topic_prefix), "mqtt_broker.topic_prefix");
    changed |= SanitizeString(mqtt.websocket_path, sizeof(mqtt.websocket_path), "mqtt_broker.websocket_path");
    if (mqtt.qos > Settings::kMQTTMaxQoS) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "mqtt_broker.qos=%u out of range, resetting to %u.", mqtt.qos,
                      Settings::kMQTTMaxQoS);
        mqtt.qos = Settings::kMQTTMaxQoS;
        changed = true;
    }
    if (mqtt.transport >= kNumMQTTTransports) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "mqtt_broker.transport=%u out of range, resetting to TCP.",
                      mqtt.transport);
        mqtt.transport = kMQTTTransportTCP;
        changed = true;
    }
    for (uint16_t i = 0; i < Settings::kWiFiSTANumExtraNetworks; i++) {
        Settings::WiFiNetwork& net = settings.wifi_sta_extra_networks[i];
        changed |= SanitizeString(net.ssid, sizeof(net.ssid), "wifi_sta_extra_networks.ssid", i);
        changed |= SanitizeString(net.password, sizeof(net.password), "wifi_sta_extra_networks.password", i);
    }
    changed |= SanitizeString(settings.ntp_server, sizeof(settings.ntp_server), "ntp_server");
    changed |= SanitizeBool(settings.swarm_enabled, "swarm_enabled");
    changed |= SanitizeString(settings.swarm_server, sizeof(settings.swarm_server), "swarm_server");
    changed |= SanitizeString(settings.swarm_token, sizeof(settings.swarm_token), "swarm_token");

    // Older firmware stored any watchdog timeout, 10 s by default.
    uint32_t watchdog_timeout_sec = Settings::ClampWatchdogTimeoutSec(settings.watchdog_timeout_sec);
    if (watchdog_timeout_sec != settings.watchdog_timeout_sec) {
        CONSOLE_WARNING("SettingsManager::Sanitize", "Watchdog timeout %lu s out of range, setting it to %lu s.",
                        (unsigned long)settings.watchdog_timeout_sec, (unsigned long)watchdog_timeout_sec);
        settings.watchdog_timeout_sec = watchdog_timeout_sec;
        changed = true;
    }

    // Baud rate 0 is invalid on hardware UARTs (but normal for the USB console).
    if (settings.baud_rates[SerialInterface::kCommsUART] == 0) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "Comms UART baud rate is 0, resetting to %lu.",
                      (unsigned long)Settings::kDefaultCommsUARTBaudrate);
        settings.baud_rates[SerialInterface::kCommsUART] = Settings::kDefaultCommsUARTBaudrate;
        changed = true;
    }
    if (settings.baud_rates[SerialInterface::kGNSSUART] == 0) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "GNSS UART baud rate is 0, resetting to %lu.",
                      (unsigned long)Settings::kDefaultGNSSUARTBaudrate);
        settings.baud_rates[SerialInterface::kGNSSUART] = Settings::kDefaultGNSSUARTBaudrate;
        changed = true;
    }

    if (settings.filter_distance_deci_nm < Settings::kMinFilterDistanceDeciNm ||
        settings.filter_distance_deci_nm > Settings::kMaxFilterDistanceDeciNm) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "filter_distance_deci_nm %lu out of range, resetting to %lu.",
                      (unsigned long)settings.filter_distance_deci_nm,
                      (unsigned long)Settings::kDefaultFilterDistanceDeciNm);
        settings.filter_distance_deci_nm = Settings::kDefaultFilterDistanceDeciNm;
        changed = true;
    }

    if (!AltitudeFilterIsValid(settings.filter_altitude_mode, settings.filter_altitude_a_ft,
                               settings.filter_altitude_b_ft)) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "filter_altitude %u,%ld,%ld invalid, resetting to off.",
                      settings.filter_altitude_mode, (long)settings.filter_altitude_a_ft,
                      (long)settings.filter_altitude_b_ft);
        settings.filter_altitude_mode = kAltitudeFilterOff;
        settings.filter_altitude_a_ft = Settings::kDefaultFilterAltitudeAFt;
        settings.filter_altitude_b_ft = Settings::kDefaultFilterAltitudeBFt;
        changed = true;
    }

    if (settings.log_level >= LogLevel::kNumLogLevels) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "log_level %u out of range, resetting to kWarnings.",
                      settings.log_level);
        settings.log_level = LogLevel::kWarnings;
        changed = true;
    }

    for (uint16_t i = 0; i < SerialInterface::kNumSerialInterfaces; i++) {
        if (settings.reporting_protocols[i] >= ReportingProtocol::kNumProtocols) {
            CONSOLE_ERROR("SettingsManager::Sanitize", "reporting_protocols[%u]=%u out of range, resetting to kNoReports.",
                          i, settings.reporting_protocols[i]);
            settings.reporting_protocols[i] = ReportingProtocol::kNoReports;
            changed = true;
        }
    }
    for (uint16_t i = 0; i < Settings::kMaxNumFeeds; i++) {
        if (settings.feed_protocols[i] >= ReportingProtocol::kNumProtocols) {
            CONSOLE_ERROR("SettingsManager::Sanitize", "feed_protocols[%u]=%u out of range, resetting to kNoReports.",
                          i, settings.feed_protocols[i]);
            settings.feed_protocols[i] = ReportingProtocol::kNoReports;
            changed = true;
        }
    }

    if (settings.subg_mode >= kNumSubGHzRadioModes) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "subg_mode %u out of range, resetting to kSubGHzRadioModeUATRx.",
                      settings.subg_mode);
        settings.subg_mode = SubGHzRadioMode::kSubGHzRadioModeUATRx;
        changed = true;
    }
    if (settings.subg_enabled != EnableState::kEnableStateExternal &&
        settings.subg_enabled != EnableState::kEnableStateDisabled &&
        settings.subg_enabled != EnableState::kEnableStateEnabled) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "subg_enabled %d out of range, resetting to kEnableStateEnabled.",
                      settings.subg_enabled);
        settings.subg_enabled = EnableState::kEnableStateEnabled;
        changed = true;
    }

    if (settings.gnss_receiver_type != kGNSSReceiverNone && settings.gnss_receiver_type != kGNSSReceiverGeneric &&
        settings.gnss_receiver_type != kGNSSReceiverUBXMIA) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "gnss_receiver_type %u out of range, resetting to kGNSSReceiverNone.",
                      settings.gnss_receiver_type);
        settings.gnss_receiver_type = kGNSSReceiverNone;
        changed = true;
    }
    // GNSS can't run without a receiver type (AT+GNSS refuses it too).
    if (settings.gnss_enabled && settings.gnss_receiver_type == kGNSSReceiverNone) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "gnss_enabled is set with receiver type NONE, disabling GNSS.");
        settings.gnss_enabled = false;
        changed = true;
    }

    if (settings.ip_mode >= kNumIPModes) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "ip_mode %u out of range, resetting to kIPModeDual.",
                      settings.ip_mode);
        settings.ip_mode = kIPModeDual;
        changed = true;
    }

    IPv4Config* ipv4_configs[] = {&settings.ethernet_ipv4, &settings.wifi_sta_ipv4};
    const char* ipv4_config_names[] = {"ethernet_ipv4", "wifi_sta_ipv4"};
    for (uint16_t i = 0; i < 2; i++) {
        changed |= SanitizeBool(ipv4_configs[i]->is_static, ipv4_config_names[i]);
        const char* error = ValidateIPv4Config(*ipv4_configs[i]);
        if (error != nullptr) {
            CONSOLE_ERROR("SettingsManager::Sanitize", "%s invalid (%s), resetting to DHCP.", ipv4_config_names[i],
                          error);
            *ipv4_configs[i] = IPv4Config();
            changed = true;
        }
    }

    IPv6Config* ipv6_configs[] = {&settings.ethernet_ipv6, &settings.wifi_sta_ipv6};
    const char* ipv6_config_names[] = {"ethernet_ipv6", "wifi_sta_ipv6"};
    for (uint16_t i = 0; i < 2; i++) {
        changed |= SanitizeBool(ipv6_configs[i]->is_static, ipv6_config_names[i]);
        const char* error = ValidateIPv6Config(*ipv6_configs[i]);
        if (error != nullptr) {
            CONSOLE_ERROR("SettingsManager::Sanitize", "%s invalid (%s), resetting to AUTO.", ipv6_config_names[i],
                          error);
            *ipv6_configs[i] = IPv6Config();
            changed = true;
        }
    }

    if (settings.ble_output_mode >= kNumBLEOutputModes) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "ble_output_mode %u out of range, turning Bluetooth output off.",
                      settings.ble_output_mode);
        settings.ble_output_mode = kBLEOutputOff;
        changed = true;
    }

    if (settings.rx_position.source >= RxPosition::kNumPositionSources) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "rx_position.source %u out of range, resetting to kPositionSourceLowestAircraft.",
                      settings.rx_position.source);
        settings.rx_position.source = RxPosition::kPositionSourceLowestAircraft;
        changed = true;
    }
    if (!AWBIsLatitude(settings.rx_position.latitude_awb)) {
        CONSOLE_ERROR("SettingsManager::Sanitize", "rx_position latitude 0x%08lx out of range, resetting to 0.",
                      static_cast<unsigned long>(settings.rx_position.latitude_awb));
        settings.rx_position.latitude_awb = 0;
        changed = true;
    }

    return changed;
}

int SettingsManager::FormatIPv4ConfigArgs(const IPv4Config& config, char* buf, size_t buf_len) {
    if (!config.is_static) {
        return snprintf(buf, buf_len, "DHCP");
    }
    char addrs[3 + IPv4Config::kNumDNSServers][IPv4Config::kAddrStrMaxLen + 1];
    FormatIPv4Addr(config.ip, addrs[0], sizeof(addrs[0]));
    FormatIPv4Addr(config.netmask, addrs[1], sizeof(addrs[1]));
    FormatIPv4Addr(config.gateway, addrs[2], sizeof(addrs[2]));
    for (uint16_t i = 0; i < IPv4Config::kNumDNSServers; i++) {
        FormatIPv4Addr(config.dns[i], addrs[3 + i], sizeof(addrs[3 + i]));
    }
    return snprintf(buf, buf_len, "%s,%s,%s,%s,%s", addrs[0], addrs[1], addrs[2], addrs[3], addrs[4]);
}

int SettingsManager::FormatIPv6ConfigArgs(const IPv6Config& config, char* buf, size_t buf_len) {
    if (!config.is_static) {
        return snprintf(buf, buf_len, "AUTO");
    }
    char addrs[2 + IPv6Config::kNumDNSServers][IPv6Config::kAddrStrMaxLen + 1];
    FormatIPv6Addr(config.ip, addrs[0], sizeof(addrs[0]));
    FormatIPv6Addr(config.gateway, addrs[1], sizeof(addrs[1]));
    for (uint16_t i = 0; i < IPv6Config::kNumDNSServers; i++) {
        FormatIPv6Addr(config.dns[i], addrs[2 + i], sizeof(addrs[2 + i]));
    }
    return snprintf(buf, buf_len, "%s/%u,%s,%s,%s", addrs[0], config.prefix_len, addrs[1], addrs[2], addrs[3]);
}

// Appends "<label><config>\r\n" to a print buffer. Returns the number of characters written.
static uint16_t PrintIPv4Config(char* buf, size_t buf_len, const char* label, const IPv4Config& config) {
    char config_str[SettingsManager::kIPv4ConfigStrMaxLen + 1];
    SettingsManager::FormatIPv4ConfigArgs(config, config_str, sizeof(config_str));
    int len = snprintf(buf, buf_len, "%s%s\r\n", label, config_str);
    return len < 0 ? 0 : (static_cast<size_t>(len) < buf_len ? len : buf_len - 1);
}

// NOTE: This function needs to be updated separately for ESP32.
void SettingsManager::Print() {
    char print_buf[500];
    uint16_t print_buf_len = 0;

    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "Settings Struct\r\n");
    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\t1090 Receiver: %s\r\n",
                              settings.r1090_rx_enabled ? "ENABLED" : "DISABLED");
    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len,
                              "\tSub-GHz Receiver: %s (%s)\r\n", settings.subg_rx_enabled ? "ENABLED" : "DISABLED",
                              kSubGHzModeStrs[settings.subg_mode < kNumSubGHzRadioModes ? settings.subg_mode : 0]);
    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len,
                              "\tRemote ID Receiver: %s (transports 0x%02X) [EXPERIMENTAL]\r\n",
                              settings.remote_id_rx_enabled ? "ENABLED" : "DISABLED", settings.remote_id_transports);
    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len,
                              "\tRemote ID Transmitter: %s (transports 0x%02X) [EXPERIMENTAL]\r\n",
                              settings.remote_id_tx_enabled ? "ENABLED" : "DISABLED",
                              settings.remote_id_tx_transports);

    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len,
                              "\tTrigger Offset Level: %d milliVolts\r\n", settings.tl_offset_mv);
    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len,
                              "\tBias Tee: \r\n\t\t1090: %s\r\n\t\tSub-GHz: %s\r\n",
                              settings.r1090_bias_tee_enabled ? "ENABLED" : "DISABLED",
                              settings.subg_bias_tee_enabled ? "ENABLED" : "DISABLED");
    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len,
                              "\tWatchdog Timeout: %lu seconds\r\n", settings.watchdog_timeout_sec);
    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\tHardware LEDs: %s\r\n",
                              settings.led_enabled ? "ENABLED" : "DISABLED");
    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\tNetwork Feeds: %s\r\n",
                              settings.feeds_enabled ? "ENABLED" : "DISABLED");
    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len,
                              "\tGNSS: %s (%s), fix notifications: %s\r\n",
                              settings.gnss_enabled ? "ENABLED" : "DISABLED",
                              GNSSReceiverTypeToStr(settings.gnss_receiver_type),
                              settings.gnss_notify ? "ENABLED" : "DISABLED");
    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\tLog Level: %s\r\n",
                              kConsoleLogLevelStrs[settings.log_level]);
    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len,
                              "\tAutomatic Updates: %s\r\n", settings.auto_update_enabled ? "ENABLED" : "DISABLED");
    CONSOLE_PRINTF("%s", print_buf);
    print_buf_len = 0;
    CONSOLE_PRINTF("\tDistance Filter: %s, %lu.%lu nm\r\n", settings.filter_distance_enabled ? "ENABLED" : "DISABLED",
                   static_cast<unsigned long>(settings.filter_distance_deci_nm / 10),
                   static_cast<unsigned long>(settings.filter_distance_deci_nm % 10));
    CONSOLE_PRINTF("\tAltitude Filter: %s, %ld, %ld ft\r\n", AltitudeFilterModeStr(settings.filter_altitude_mode),
                   (long)settings.filter_altitude_a_ft, (long)settings.filter_altitude_b_ft);
    char redacted_swarm_token[Settings::kSwarmTokenMaxLen + 1];
    RedactPassword(const_cast<char*>(settings.swarm_token), redacted_swarm_token, Settings::kSwarmTokenMaxLen);
    CONSOLE_PRINTF("\tSwarm Reports: %s, %s, token %s\r\n", settings.swarm_enabled ? "ENABLED" : "DISABLED",
                   settings.swarm_server, redacted_swarm_token);
    CONSOLE_PRINTF("\tBluetooth Output: %s\r\n", BLEOutputModeToStr(settings.ble_output_mode));

#ifdef ON_PICO
    // Only print serial reporting protocols on master, where we aren't constrained by log message size.
    print_buf_len +=
        snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\tReporting Protocols:\r\n");
    CONSOLE_PRINTF("%s", print_buf);
    print_buf_len = 0;
    for (uint16_t i = 0; i < SerialInterface::kNumSerialInterfaces; i++) {
        print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\t\t%s: %s\r\n",
                                  kSerialInterfaceStrs[i], kReportingProtocolStrs[settings.reporting_protocols[i]]);
    }
    print_buf_len +=
        snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\tComms UART Baud Rate: %lu baud\r\n",
                 settings.baud_rates[SettingsManager::SerialInterface::kCommsUART]);
    print_buf_len +=
        snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\tGNSS UART Baud Rate: %lu baud\r\n",
                 settings.baud_rates[SettingsManager::SerialInterface::kGNSSUART]);
    CONSOLE_PRINTF("%s", print_buf);
    print_buf_len = 0;
#endif

    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\tESP32: %s\r\n",
                              settings.core_network_settings.esp32_enabled ? "ENABLED" : "DISABLED");
    print_buf_len += snprintf(
        print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\tSub-GHz Radio: %s\r\n",
        settings.subg_enabled == SettingsManager::EnableState::kEnableStateEnabled
            ? "ENABLED"
            : (settings.subg_enabled == SettingsManager::EnableState::kEnableStateExternal ? "EXTERNAL" : "DISABLED"));
    CONSOLE_PRINTF("%s", print_buf);
    print_buf_len = 0;

#ifndef ON_TI
    // Print WiFi AP settings.
    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\tWiFi AP: %s\r\n",
                              settings.core_network_settings.wifi_ap_enabled ? "ENABLED" : "DISABLED");
    if (settings.core_network_settings.wifi_ap_enabled) {
        // Access Point settings. Don't censor password.
        print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\t\tChannel: %d\r\n",
                                  settings.core_network_settings.wifi_ap_channel);
        print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\t\tSSID: %s\r\n",
                                  settings.core_network_settings.wifi_ap_ssid);
        print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\t\tPassword: %s\r\n",
                                  settings.core_network_settings.wifi_ap_password);
    }
    CONSOLE_PRINTF("%s", print_buf);
    print_buf_len = 0;

    // Print WiFi Station settings.
    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\tWiFi STA: %s\r\n",
                              settings.core_network_settings.wifi_sta_enabled ? "ENABLED" : "DISABLED");
    if (settings.core_network_settings.wifi_sta_enabled) {
        // Station settings. Censor password.
        print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\t\tSSID: %s\r\n",
                                  settings.core_network_settings.wifi_sta_ssid);
        char redacted_wifi_sta_password[Settings::kWiFiPasswordMaxLen];
        RedactPassword(settings.core_network_settings.wifi_sta_password, redacted_wifi_sta_password,
                       strnlen(settings.core_network_settings.wifi_sta_password, Settings::kWiFiPasswordMaxLen));
        print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\t\tPassword: %s\r\n",
                                  redacted_wifi_sta_password);
    }
    CONSOLE_PRINTF("%s", print_buf);
    print_buf_len = 0;
    for (uint16_t i = 0; settings.core_network_settings.wifi_sta_enabled && i < Settings::kWiFiSTANumExtraNetworks; i++) {
        const Settings::WiFiNetwork& net = settings.wifi_sta_extra_networks[i];
        if (net.ssid[0] == '\0') continue;
        char redacted[Settings::kWiFiPasswordMaxLen + 1];
        RedactPassword(const_cast<char*>(net.password), redacted, Settings::kWiFiPasswordMaxLen);
        CONSOLE_PRINTF("\t\tNetwork %d SSID: %s\r\n\t\tNetwork %d Password: %s\r\n", i + 2, net.ssid, i + 2, redacted);
    }
#endif

#ifdef ON_PICO
    // Only print feed stuff on the master, where we aren't constrained by log message size.
    // Print Ethernet settings.
    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len, "\tEthernet: %s\r\n",
                              settings.core_network_settings.ethernet_enabled ? "ENABLED" : "DISABLED");
    print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len,
                              "\tIP Mode (Ethernet, WiFi Station): %s\r\n", IPModeToStr(settings.ip_mode));
    print_buf_len += PrintIPv4Config(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len,
                                     "\tEthernet IPv4: ", settings.ethernet_ipv4);
    print_buf_len += PrintIPv4Config(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len,
                                     "\tWiFi Station IPv4: ", settings.wifi_sta_ipv4);

    CONSOLE_PRINTF("%s", print_buf);
    print_buf_len = 0;

    char ipv6_config_str[kIPv6ConfigStrMaxLen + 1];
    FormatIPv6ConfigArgs(settings.ethernet_ipv6, ipv6_config_str, sizeof(ipv6_config_str));
    CONSOLE_PRINTF("\tEthernet IPv6: %s\r\n", ipv6_config_str);
    FormatIPv6ConfigArgs(settings.wifi_sta_ipv6, ipv6_config_str, sizeof(ipv6_config_str));
    CONSOLE_PRINTF("\tWiFi Station IPv6: %s\r\n", ipv6_config_str);

    // Print feed settings.
    CONSOLE_PRINTF("\tFeed URIs:\r\n");
    for (uint16_t i = 0; i < Settings::kMaxNumFeeds; i++) {
        print_buf_len += snprintf(print_buf + print_buf_len, sizeof(print_buf) - print_buf_len,
                                  "\t\t%d URI:%s Port:%d %s Protocol:%s Transport:%s ID:", i,
                                  settings.feed_uris[i], settings.feed_ports[i],
                                  settings.feed_is_active[i] ? "ACTIVE" : "INACTIVE",
                                  kReportingProtocolStrs[settings.feed_protocols[i]],
                                  kFeedTransportStrs[settings.feed_transports[i]]);
        if (sizeof(print_buf) - print_buf_len > kFeedUUIDStrLen) {
            FeedUUIDToStr(settings.feed_uuids[i], print_buf + print_buf_len);
        }
        CONSOLE_PRINTF("%s\r\n", print_buf);
        print_buf_len = 0;
    }
    const Settings::MQTTBroker& mqtt = settings.mqtt_broker;
    CONSOLE_PRINTF("\tMQTT broker: %s:%u %s%s QoS:%u Prefix:%s User:%s\r\n", mqtt.host, mqtt.port,
                   kMQTTTransportStrs[mqtt.transport], mqtt.tls ? " TLS" : "", mqtt.qos,
                   mqtt.topic_prefix[0] ? mqtt.topic_prefix : "adsbee", mqtt.username);
#endif
}

void SettingsManager::PrintAT() {
    // AT+BAUD_RATE
    // Note: Baud rate cannot be changed for CONSOLE since it is a virtual COM port. Don't print its baud rate.
    for (uint16_t i = SerialInterface::kCommsUART; i < SerialInterface::kNumSerialInterfaces; i++) {
        CONSOLE_PRINTF("AT+BAUD_RATE=%s,%lu\r\n", kSerialInterfaceStrs[i], settings.baud_rates[i]);
    }

    // AT+BIAS_TEE_ENABLE
    CONSOLE_PRINTF("AT+BIAS_TEE_ENABLE=%d\r\n", settings.r1090_bias_tee_enabled);

    // AT+DEVICE_INFO: Don't store this.

    // AT+ESP32_ENABLE
    CONSOLE_PRINTF("AT+ESP32_ENABLE=%d\r\n", settings.core_network_settings.esp32_enabled);

    // AT+FEED
    for (uint16_t i = 0; i < Settings::kMaxNumFeeds; i++) {
        // "-" clears the URI; an empty one would keep what the slot has.
        CONSOLE_PRINTF("AT+FEED=%d,%s,%u,%d,%s\r\n", i, settings.feed_uris[i][0] ? settings.feed_uris[i] : "-",
                       settings.feed_ports[i], settings.feed_is_active[i],
                       kReportingProtocolStrs[settings.feed_protocols[i]]);
    }

    // AT+LED_ENABLE
    CONSOLE_PRINTF("AT+LED_ENABLE=%d\r\n", settings.led_enabled);

    // AT+FEED_ENABLE
    CONSOLE_PRINTF("AT+FEED_ENABLE=%d\r\n", settings.feeds_enabled);

    // AT+GNSS
    CONSOLE_PRINTF("AT+GNSS=%d,%s,%d\r\n", settings.gnss_enabled,
                   GNSSReceiverTypeToStr(settings.gnss_receiver_type), settings.gnss_notify);

    // AT+LOG_LEVEL
    CONSOLE_PRINTF("AT+LOG_LEVEL=%s\r\n", kConsoleLogLevelStrs[settings.log_level]);

    // AT+MAVLINK_ID
    CONSOLE_PRINTF("AT+MAVLINK_ID=%u,%u\r\n", settings.mavlink_system_id, settings.mavlink_component_id);

    // AT+PROTOCOL_OUT
    for (uint16_t i = 0; i < SerialInterface::kNumSerialInterfaces; i++) {
        CONSOLE_PRINTF("AT+PROTOCOL_OUT=%s,%s\r\n", kSerialInterfaceStrs[i],
                       kReportingProtocolStrs[settings.reporting_protocols[i]]);
    }

    // AT+RX_ENABLE
    CONSOLE_PRINTF("AT+RX_ENABLE=%d\r\n", settings.r1090_rx_enabled);

    // AT+RX_POSITION: only what the source is set with. The rest is where the unit is now.
    const RxPosition& rx_position = settings.rx_position;
    const char* position_source_str = RxPosition::kPositionSourceStrs[rx_position.source];
    if (rx_position.source == RxPosition::kPositionSourceFixed) {
        char lat_str[kAWBDegStrMaxLen], lon_str[kAWBDegStrMaxLen];
        FormatAWBDeg(lat_str, sizeof(lat_str), rx_position.latitude_awb, 6);
        FormatAWBDeg(lon_str, sizeof(lon_str), rx_position.longitude_awb, 6);
        // Rounded here: AT+RX_POSITION refuses the 360.0 that printf makes of 359.97.
        unsigned heading_deci_deg = static_cast<unsigned>(rx_position.heading_deg * 10.0f + 0.5f) % 3600;
        CONSOLE_PRINTF("AT+RX_POSITION=%s,%s,%s,%ld,%ld,%u.%u,%ld\r\n", position_source_str, lat_str, lon_str,
                       (long)rx_position.gnss_altitude_ft, (long)rx_position.baro_altitude_ft, heading_deci_deg / 10,
                       heading_deci_deg % 10, (long)rx_position.speed_kts);
    } else if (rx_position.source == RxPosition::kPositionSourceAircraftMatchingICAO) {
        CONSOLE_PRINTF("AT+RX_POSITION=%s,%06lX\r\n", position_source_str, (unsigned long)rx_position.icao_address);
    } else {
        CONSOLE_PRINTF("AT+RX_POSITION=%s\r\n", position_source_str);
    }

    // AT+SUBG_ENABLE
    CONSOLE_PRINTF("AT+SUBG_ENABLE=%s\r\n", SettingsManager::EnableStateToATValueStr(settings.subg_enabled));

    // AT+SUBG_MODE
    CONSOLE_PRINTF("AT+SUBG_MODE=%s\r\n",
                   kSubGHzModeStrs[settings.subg_mode < kNumSubGHzRadioModes ? settings.subg_mode : 0]);

    // AT+TL_OFFSET
    CONSOLE_PRINTF("AT+TL_OFFSET=%u\r\n", settings.tl_offset_mv);

    // AT+WATCHDOG
    CONSOLE_PRINTF("AT+WATCHDOG=%lu\r\n", settings.watchdog_timeout_sec);

    // AT+REMOTE_ID
    char transports[RemoteIDGuard::kTransportsStrMaxLen];
    CONSOLE_PRINTF("AT+REMOTE_ID=%d,%s\r\n", settings.remote_id_rx_enabled,
                   RemoteIDGuard::TransportsStr(settings.remote_id_transports, transports, sizeof(transports)));

    // Commands older firmware doesn't know go last: a replay there stops at the first error.
    // AT+AUTO_UPDATE
    CONSOLE_PRINTF("AT+AUTO_UPDATE=%d\r\n", settings.auto_update_enabled);

    // AT+FILTER_DISTANCE_NM
    CONSOLE_PRINTF("AT+FILTER_DISTANCE_NM=%d,%lu.%lu\r\n", settings.filter_distance_enabled,
                   static_cast<unsigned long>(settings.filter_distance_deci_nm / 10),
                   static_cast<unsigned long>(settings.filter_distance_deci_nm % 10));
    // AT+MQTT. "-" is an empty string.
    const Settings::MQTTBroker& mqtt = settings.mqtt_broker;
    CONSOLE_PRINTF("AT+MQTT=%s,%u,%s,%s,%d,%u,%s,%s,%s\r\n", mqtt.host[0] ? mqtt.host : "-", mqtt.port,
                   mqtt.username[0] ? mqtt.username : "-", mqtt.password[0] ? mqtt.password : "-", mqtt.tls, mqtt.qos,
                   mqtt.topic_prefix[0] ? mqtt.topic_prefix : "-", kMQTTTransportStrs[mqtt.transport],
                   mqtt.websocket_path[0] ? mqtt.websocket_path : "-");
    // AT+FEED transports: the five-argument AT+FEED lines above keep a feed's transport unless its protocol changes.
    for (uint16_t i = 0; i < Settings::kMaxNumFeeds; i++) {
        CONSOLE_PRINTF("AT+FEED=%d,,,,,%s\r\n", i, kFeedTransportStrs[settings.feed_transports[i]]);
    }
    // AT+ASTERIX_SAC_SIC
    CONSOLE_PRINTF("AT+ASTERIX_SAC_SIC=%u,%u\r\n", settings.asterix_sac, settings.asterix_sic);

    // AT+NTP_SERVER
    CONSOLE_PRINTF("AT+NTP_SERVER=%s\r\n", settings.ntp_server);

    // AT+FILTER_ALTITUDE_FT
    CONSOLE_PRINTF("AT+FILTER_ALTITUDE_FT=%s,%ld,%ld\r\n", AltitudeFilterModeStr(settings.filter_altitude_mode),
                   (long)settings.filter_altitude_a_ft, (long)settings.filter_altitude_b_ft);

    // AT+SWARM. "-" is an empty string.
    CONSOLE_PRINTF("AT+SWARM=%d,%s,%s\r\n", settings.swarm_enabled, settings.swarm_server[0] ? settings.swarm_server : "-",
                   settings.swarm_token[0] ? settings.swarm_token : "-");

    // AT+BLE_OUTPUT
    CONSOLE_PRINTF("AT+BLE_OUTPUT=%s\r\n", BLEOutputModeToStr(settings.ble_output_mode));

    // The network settings, last. These commands only store a value; the next command that passes the settings on to the
    // ESP32 restarts it with them, which cuts off whoever restores this dump over the network. Nothing after them may do
    // that but AT+SETTINGS=SAVE.
    // AT+ETHERNET
    CONSOLE_PRINTF("AT+ETHERNET=%d\r\n", settings.core_network_settings.ethernet_enabled);

    // AT+WIFI_AP
    CONSOLE_PRINTF("AT+WIFI_AP=%d,%s,%s,%d\r\n", settings.core_network_settings.wifi_ap_enabled,
                   settings.core_network_settings.wifi_ap_ssid, settings.core_network_settings.wifi_ap_password,
                   settings.core_network_settings.wifi_ap_channel);

    // AT+WIFI_STA
    CONSOLE_PRINTF("AT+WIFI_STA=%d,%s,%s\r\n", settings.core_network_settings.wifi_sta_enabled,
                   settings.core_network_settings.wifi_sta_ssid, settings.core_network_settings.wifi_sta_password);
    for (uint16_t i = 0; i < Settings::kWiFiSTANumExtraNetworks; i++) {
        const Settings::WiFiNetwork& net = settings.wifi_sta_extra_networks[i];
        if (net.ssid[0] != '\0') {
            CONSOLE_PRINTF("AT+WIFI_STA_NETWORK=%d,%s,%s\r\n", i + 2, net.ssid, net.password);
        }
    }

    // AT+HOSTNAME: only a chosen one. The default holds the unit's serial number, and a dump restored on another unit
    // must not give it that name.
    const char* hostname = settings.core_network_settings.hostname;
    if (hostname[0] != '\0' && !IsDefaultHostname(hostname)) {
        CONSOLE_PRINTF("AT+HOSTNAME=%s\r\n", hostname);
    }

    // AT+IP_MODE
    CONSOLE_PRINTF("AT+IP_MODE=%s\r\n", IPModeToStr(settings.ip_mode));

    // AT+ETHERNET_IP, AT+WIFI_STA_IP: one line per address family.
    char ipv4_config_str[kIPv4ConfigStrMaxLen + 1];
    char ipv6_config_str[kIPv6ConfigStrMaxLen + 1];
    FormatIPv4ConfigArgs(settings.ethernet_ipv4, ipv4_config_str, sizeof(ipv4_config_str));
    FormatIPv6ConfigArgs(settings.ethernet_ipv6, ipv6_config_str, sizeof(ipv6_config_str));
    CONSOLE_PRINTF("AT+ETHERNET_IP=IPV4,%s\r\nAT+ETHERNET_IP=IPV6,%s\r\n", ipv4_config_str, ipv6_config_str);
    FormatIPv4ConfigArgs(settings.wifi_sta_ipv4, ipv4_config_str, sizeof(ipv4_config_str));
    FormatIPv6ConfigArgs(settings.wifi_sta_ipv6, ipv6_config_str, sizeof(ipv6_config_str));
    CONSOLE_PRINTF("AT+WIFI_STA_IP=IPV4,%s\r\nAT+WIFI_STA_IP=IPV6,%s\r\n", ipv4_config_str, ipv6_config_str);

    // Not in the dump: AT+FEED_RECEIVER_ID and AT+REMOTE_ID_TX say who this unit is; another unit must not send them.
}
