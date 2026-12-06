#include "settings.hh"

#include "comms.hh"
#include "heap_diagnostics.hh"
#include "ble/ble_output.hh"
#include "remote_id/remote_id_manager.hh"
#include "esp_system.h"
#include "task_utils.hh"

namespace {

void RestartForBarometerPinHandoff(void*) { esp_restart(); }

}  // namespace

bool SettingsManager::Apply() {
    static bool first_apply_complete = false;
    static bool previous_bmp280_enabled = false;
    if (first_apply_complete && previous_bmp280_enabled != settings.bmp280_enabled &&
        settings.core_network_settings.ethernet_enabled) {
        CONSOLE_WARNING("SettingsManager::Apply",
                        "BMP280 enable changed while Ethernet is configured; rebooting to hand off GPIO 47/48.");
        if (ScheduleDelayedFunctionCall(1000, RestartForBarometerPinHandoff) != ESP_OK) {
            CONSOLE_ERROR("SettingsManager::Apply", "Failed to schedule pin handoff reboot; rebooting immediately.");
            esp_restart();
        }
    }

    bool ethernet_restart_required = false;
    bool wifi_sta_restart_required = false;
    bool wifi_ap_restart_required = false;

    // Check if the hostname has changed.
    if (strcmp(comms_manager.hostname, settings.core_network_settings.hostname) != 0) {
        // Restart all network interfaces if the hostname has changed.
        ethernet_restart_required = true;
        wifi_sta_restart_required = true;
        wifi_ap_restart_required = true;
    }

    // Apply the hostname.
    strncpy(comms_manager.hostname, settings.core_network_settings.hostname, Settings::kHostnameMaxLen);
    comms_manager.hostname[Settings::kHostnameMaxLen] = '\0';

    // Check if Ethernet settings have changed.
    if (comms_manager.ethernet_enabled != settings.core_network_settings.ethernet_enabled) {
        ethernet_restart_required = true;
    }

    // Apply the Ethernet settings.
    comms_manager.ethernet_enabled = settings.core_network_settings.ethernet_enabled;

    // The IP mode is set when the Ethernet and WiFi station netifs are created.
    if (comms_manager.ip_mode != settings.ip_mode) {
        ethernet_restart_required |= settings.core_network_settings.ethernet_enabled;
        wifi_sta_restart_required |= settings.core_network_settings.wifi_sta_enabled;
    }
    comms_manager.ip_mode = settings.ip_mode;

    // A restart brings a fresh netif: back to DHCP, or the new static address on the next link up.
    if (memcmp(&comms_manager.ethernet_ipv4, &settings.ethernet_ipv4, sizeof(IPv4Config)) != 0) {
        ethernet_restart_required |= settings.core_network_settings.ethernet_enabled;
    }
    if (memcmp(&comms_manager.wifi_sta_ipv4, &settings.wifi_sta_ipv4, sizeof(IPv4Config)) != 0) {
        wifi_sta_restart_required |= settings.core_network_settings.wifi_sta_enabled;
    }
    comms_manager.ethernet_ipv4 = settings.ethernet_ipv4;
    comms_manager.wifi_sta_ipv4 = settings.wifi_sta_ipv4;
    if (memcmp(&comms_manager.ethernet_ipv6, &settings.ethernet_ipv6, sizeof(IPv6Config)) != 0) {
        ethernet_restart_required |= settings.core_network_settings.ethernet_enabled;
    }
    if (memcmp(&comms_manager.wifi_sta_ipv6, &settings.wifi_sta_ipv6, sizeof(IPv6Config)) != 0) {
        wifi_sta_restart_required |= settings.core_network_settings.wifi_sta_enabled;
    }
    comms_manager.ethernet_ipv6 = settings.ethernet_ipv6;
    comms_manager.wifi_sta_ipv6 = settings.wifi_sta_ipv6;

    // Check if the AP settings have changed.
    if (comms_manager.wifi_ap_enabled != settings.core_network_settings.wifi_ap_enabled ||
        (comms_manager.wifi_ap_enabled &&
         (comms_manager.wifi_ap_channel != settings.core_network_settings.wifi_ap_channel ||
          strcmp(comms_manager.wifi_ap_ssid, settings.core_network_settings.wifi_ap_ssid) != 0 ||
          strcmp(comms_manager.wifi_ap_password, settings.core_network_settings.wifi_ap_password) != 0))) {
        wifi_ap_restart_required = true;
    }
    // Apply the AP settings.
    comms_manager.wifi_ap_enabled = settings.core_network_settings.wifi_ap_enabled;
    comms_manager.wifi_ap_channel = settings.core_network_settings.wifi_ap_channel;
    strncpy(comms_manager.wifi_ap_ssid, settings.core_network_settings.wifi_ap_ssid,
            SettingsManager::Settings::kWiFiSSIDMaxLen + 1);
    strncpy(comms_manager.wifi_ap_password, settings.core_network_settings.wifi_ap_password,
            SettingsManager::Settings::kWiFiPasswordMaxLen + 1);

    // Check if the Station settings have changed.
    if (comms_manager.wifi_sta_enabled != settings.core_network_settings.wifi_sta_enabled ||
        (comms_manager.wifi_sta_enabled &&
         (strcmp(comms_manager.wifi_sta_ssid, settings.core_network_settings.wifi_sta_ssid) != 0 ||
          strcmp(comms_manager.wifi_sta_password, settings.core_network_settings.wifi_sta_password) != 0 ||
          memcmp(comms_manager.wifi_sta_extra_networks, settings.wifi_sta_extra_networks,
                 sizeof(settings.wifi_sta_extra_networks)) != 0))) {
        wifi_sta_restart_required = true;
    }

    // Apply the Station settings.
    comms_manager.wifi_sta_enabled = settings.core_network_settings.wifi_sta_enabled;
    strncpy(comms_manager.wifi_sta_ssid, settings.core_network_settings.wifi_sta_ssid,
            SettingsManager::Settings::kWiFiSSIDMaxLen + 1);
    strncpy(comms_manager.wifi_sta_password, settings.core_network_settings.wifi_sta_password,
            SettingsManager::Settings::kWiFiPasswordMaxLen + 1);
    memcpy(comms_manager.wifi_sta_extra_networks, settings.wifi_sta_extra_networks,
           sizeof(settings.wifi_sta_extra_networks));

    // Restart network interfaces if necessary.
    if (ethernet_restart_required) {
        if (!comms_manager.EthernetDeInit()) {
            CONSOLE_ERROR("SettingsManager::Apply", "Failed to deinitialize Ethernet.");
            return false;
        }
        if (settings.core_network_settings.ethernet_enabled && !comms_manager.EthernetInit()) {
            CONSOLE_ERROR("SettingsManager::Apply", "Failed to initialize Ethernet.");
            return false;
        }
        HeapDiagnostics::Mark("eth");
    }

    if (wifi_ap_restart_required || wifi_sta_restart_required) {
        if (!comms_manager.WiFiDeInit()) {
            CONSOLE_ERROR("SettingsManager::Apply", "Failed to deinitialize WiFi.");
            return false;
        }
        if ((settings.core_network_settings.wifi_ap_enabled || settings.core_network_settings.wifi_sta_enabled) &&
            !comms_manager.WiFiInit()) {
            CONSOLE_ERROR("SettingsManager::Apply", "Failed to initialize WiFi.");
            return false;
        }
        HeapDiagnostics::Mark("wifi");
    }

    // Reconfigure Remote ID now that the WiFi/Ethernet state is settled.
    remote_id_manager.Apply();
    ble_output.Apply();

    previous_bmp280_enabled = settings.bmp280_enabled;
    first_apply_complete = true;
    return true;
}