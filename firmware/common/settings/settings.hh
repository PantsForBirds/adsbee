#ifndef SETTINGS_HH_
#define SETTINGS_HH_

#include <cstddef>  // for offsetof
#include <cstdint>
#include <functional>  // for strtoull

#include "crc.hh"
#include "macros.hh"
#include "altitude_filter.hh"
#include "gnss_settings_options.hh"
#include "ipv4_config.hh"
#include "ipv6_config.hh"
#include "unit_conversions.hh"  // DeciNmToMeters
#include "uuid.hh"
#include "stdio.h"
#include "stdlib.h"  // for strtoull
#include "string.h"  // for memset
#include "strings.h"  // for strcasecmp
#ifdef ON_PICO
#include "pico/rand.h"
#endif

static constexpr uint32_t kSettingsVersion = 22;  // Change this when settings format changes!
static constexpr uint32_t kDeviceInfoVersion = 2;

class SettingsManager : public GNSSSettingsOptions {
   public:
    // Serial Interface enum and string conversion array.
    enum SerialInterface : uint16_t { kConsole = 0, kCommsUART, kGNSSUART, kNumSerialInterfaces };
    static constexpr uint16_t kSerialInterfaceStrMaxLen = 30;
    static const char kSerialInterfaceStrs[SerialInterface::kNumSerialInterfaces][kSerialInterfaceStrMaxLen];

    enum LogLevel : uint16_t { kSilent = 0, kErrors, kWarnings, kInfo, kNumLogLevels };
    static constexpr uint16_t kConsoleLogLevelStrMaxLen = 30;
    static const char kConsoleLogLevelStrs[LogLevel::kNumLogLevels][kConsoleLogLevelStrMaxLen];

    static const uint16_t kSubGHzModeStrMaxLen = 30;  // Length of Sub-GHz mode strings.

    // Reporting Protocol enum and string conversion array.
    enum ReportingProtocol : uint16_t {
        kNoReports = 0,
        kRaw,
        kBeast,
        kBeastNoUAT,
        kBeastNoUATUplink,
        kCSBee,
        kMAVLINK1,
        kMAVLINK2,
        kGDL90,
        kAircraftJSON,
        kGDL90NoUATUplink,  // Appended (not next to kGDL90): values are flash-persisted, don't renumber.
        kAircraftJSONUATUplink,  // Aircraft JSON plus one line per UAT ground uplink.
        kASTERIX,                // EUROCONTROL ASTERIX CAT021 target reports and CAT023 status.
        kNumProtocols
    };
    static constexpr uint16_t kReportingProtocolStrMaxLen = 30;
    static const char kReportingProtocolStrs[ReportingProtocol::kNumProtocols][kReportingProtocolStrMaxLen];

    // How a network feed reaches its destination. Values are flash-persisted: only append.
    enum FeedTransport : uint8_t {
        kFeedTransportTCP = 0,  // Stream to a TCP server.
        kFeedTransportUDP,      // Datagrams of whole frames to a host, broadcast or multicast address.
        kFeedTransportMQTT,     // Publish to an MQTT broker.
        kNumFeedTransports
    };
    static constexpr uint16_t kFeedTransportStrMaxLen = 5;
    static const char kFeedTransportStrs[kNumFeedTransports][kFeedTransportStrMaxLen];

    /**
     * Transport a new feed of a protocol uses when none is given: TCP for aggregator protocols, UDP for protocols that
     * local devices listen for and for ASTERIX, MQTT for aircraft JSON.
     */
    static constexpr FeedTransport DefaultFeedTransport(ReportingProtocol protocol) {
        switch (protocol) {
            case kMAVLINK1:
            case kMAVLINK2:
            case kGDL90:
            case kGDL90NoUATUplink:
            case kASTERIX:
                return kFeedTransportUDP;
            case kAircraftJSON:
            case kAircraftJSONUATUplink:
                return kFeedTransportMQTT;
            default:
                return kFeedTransportTCP;
        }
    }

    // How the MQTT client reaches the broker. Values are flash-persisted: only append.
    enum MQTTTransport : uint8_t {
        kMQTTTransportTCP = 0,    // MQTT on its own port (1883, or 8883 with TLS).
        kMQTTTransportWebSocket,  // MQTT inside a WebSocket (port 80, or 443 with TLS), for brokers behind web proxies.
        kNumMQTTTransports
    };
    static constexpr uint16_t kMQTTTransportStrMaxLen = 4;
    static const char kMQTTTransportStrs[kNumMQTTTransports][kMQTTTransportStrMaxLen];
    static constexpr uint16_t kDefaultMQTTPort = 1883;

    static constexpr uint8_t kWiFiAPChannelMax = 11;  // Operation in channels 12-14 avoided in USA.

    enum EnableState : int8_t {
        kEnableStateExternal = -1,  // Enable GPIO pin is high impedance.
        kEnableStateDisabled = 0,
        kEnableStateEnabled = 1
    };

    // IP versions used on the Ethernet and WiFi station interfaces. The WiFi access point is always IPv4.
    enum IPMode : uint8_t {
        kIPModeIPv4 = 0,  // IPv4 only (DHCP or static).
        kIPModeDual,      // IPv4 (DHCP or static) and IPv6 (link-local plus SLAAC or static).
        kIPModeIPv6,      // IPv6 only (link-local plus SLAAC or static), no IPv4.
        kNumIPModes
    };
    static constexpr uint16_t kIPModeStrMaxLen = 4;  // Longest AT string ("IPV4", "DUAL", "IPV6").

    // What the ESP32 streams to one Bluetooth LE client (AT+BLE_OUTPUT). Append new modes; never renumber.
    enum BLEOutputMode : uint8_t {
        kBLEOutputOff = 0,
        kBLEOutputGDL90 = 1,      // The GDL90 the WiFi access point sends on UDP port 4000.
        kBLEOutputFLARMNMEA = 2,  // FLARM data port sentences (PFLAU, PFLAA, GPRMC, GPGGA) for gliding apps.
        kNumBLEOutputModes
    };

    // Mode setting for the Sub-GHz radio (AT+SUBG_MODE). Values are flash-persisted: append new modes, don't renumber.
    enum SubGHzRadioMode : uint8_t {
        kSubGHzRadioModeUATRx = 0,       // UAT mode (978MHz receiver).
        kSubGHzRadioModeADSLRx868_2MHz,  // ADS-L M-band receiver on 868.2 MHz.
        kSubGHzRadioModeADSLRx868_4MHz,  // ADS-L M-band receiver on 868.4 MHz.
        kNumSubGHzRadioModes
    };
    static const char kSubGHzModeStrs[kNumSubGHzRadioModes][kSubGHzModeStrMaxLen];
    static constexpr bool SubGHzModeIsADSL(SubGHzRadioMode mode) {
        return mode == kSubGHzRadioModeADSLRx868_2MHz || mode == kSubGHzRadioModeADSLRx868_4MHz;
    }

    // Power source for the Sub-GHz radio. Append new sources, don't renumber: 0 must stay DC/DC.
    enum SubGHzSupply : uint8_t {
        kSubGHzSupplyDCDC = 0,  // Internal DC/DC (TI default).
        kSubGHzSupplyGLDO = 1,  // Global LDO.
    };
    static constexpr SubGHzSupply kDefaultSubGHzSupply = kSubGHzSupplyDCDC;  // Applies here and in pico bsp.hh

    // Broadcast Remote ID transports, as a bitmask stored in Settings::remote_id_transports. Whether a requested
    // transport actually runs additionally depends on the hardware build (PSRAM vs not) and the WiFi/ethernet state;
    // the ESP32 reports the resolved live state back in ObjectDictionary::ESP32DeviceStatus::remote_id_status.
    enum RemoteIDTransport : uint8_t {
        kRemoteIDTransportBLE4 = 1 << 0,        // Bluetooth 4 legacy advertising (1M PHY).
        kRemoteIDTransportBLE5Long = 1 << 1,    // Bluetooth 5 Long Range (Coded PHY S=8) extended advertising.
        kRemoteIDTransportWiFiBeacon = 1 << 2,  // WiFi beacon vendor-specific IE.
    };

    // Receiver position settings.
    struct __attribute__((packed)) RxPosition {
        enum PositionSource : uint8_t {
            kPositionSourceNone = 0,
            kPositionSourceFixed = 1,
            kPositionSourceGNSS = 2,
            kPositionSourceLowestAircraft = 3,
            kPositionSourceAircraftMatchingICAO = 4,
            kNumPositionSources
        };

        static const uint16_t kPositionSourceStrMaxLen = 32;
        static const char kPositionSourceStrs[kNumPositionSources][kPositionSourceStrMaxLen];

        PositionSource source = kPositionSourceLowestAircraft;
        uint32_t latitude_awb = 0;   // WGS84, AWB (see geo_utils.hh)
        uint32_t longitude_awb = 0;  // WGS84, AWB
        // Feet. GNSS source: above MSL (GGA altitude). Aircraft sources: the aircraft's geometric altitude, which
        // ADS-B references to the WGS-84 ellipsoid. Fixed source: as entered.
        int32_t gnss_altitude_ft = 0;
        int32_t baro_altitude_ft = 0;  // Feet, pressure altitude (29.92 inHg). A GNSS source leaves it unchanged.
        float heading_deg = 0.0;       // Degrees from true north (course over ground for a GNSS source)
        int32_t speed_kts = 0;         // Speed over ground in knots
        uint32_t icao_address =
            0;  // ICAO address to use for position bootstrap when source is kPositionSourceAircraftMatchingICAO, or the
                // ICAO of the lowest plane being tracked when source is kPositionSourceLowestAircraft.

        /**
         * Whether a position resolved from `source` describes THIS device, and may therefore be broadcast as our own
         * position (currently: Remote ID transmit).
         *
         * Only kPositionSourceFixed (a coordinate the operator entered for this device) and kPositionSourceGNSS (this
         * device's own fix) qualify. The aircraft-derived sources carry a *received* aircraft's position:
         * kPositionSourceLowestAircraft and kPositionSourceAircraftMatchingICAO copy the lat/lon of a tracked Mode S /
         * UAT target. Broadcasting one of those would assert "this is where I am" using a real, possibly crewed
         * aircraft's coordinate -- placing a fabricated drone, and a fabricated operator location, on top of it. They
         * are legitimate as a *receiver* reference position (range calculations, CPR decoding), never as a transmitted
         * one. kPositionSourceNone carries no position at all.
         *
         * Lives here, rather than beside the transmitter, because both processors need the same answer: the ESP32
         * enforces it (RemoteIDTransmitter::RefreshFromDeviceState) and the RP2040 warns about it from the AT console.
         * A static member function adds no storage, so the packed layout above is unaffected.
         */
        static bool MayBeTransmittedAsOwnPosition(PositionSource source) {
            return source == kPositionSourceFixed || source == kPositionSourceGNSS;
        }

        /**
         * Receiver altitude for AT+FILTER_ALTITUDE_FT's near-receiver mode: the GNSS altitude for a GNSS fix (it has no
         * barometric altitude), otherwise the barometric altitude, falling back to the GNSS altitude when that is 0
         * (not entered, or not known for the aircraft the position comes from).
         */
        int32_t FilterAltitudeFt() const {
            if (source == kPositionSourceGNSS || baro_altitude_ft == 0) {
                return gnss_altitude_ft;
            }
            return baro_altitude_ft;
        }
    };

    struct DeviceInfo;  // Below.

    // This struct contains nonvolatile settings that should persist across reboots but may be overwritten during a
    // firmware upgrade if the format of the settings struct changes.
    struct alignas(4) Settings {
        static constexpr int kDefaultTLOffsetMV = 600;  // [mV]
        // AT+WATCHDOG, in seconds, 0 = off. The RP2040's watchdog can't count longer than 8.39 s. The main loop can go
        // more than 5 s without feeding it: it waits 5 s for a silent ESP32 before restarting it, for the payload of
        // an AT+OTA=WRITE, and for a restarted CC1312.
        static constexpr uint32_t kMinWatchdogTimeoutSec = 7;
        static constexpr uint32_t kMaxWatchdogTimeoutSec = 8;
        static constexpr uint32_t kDefaultWatchdogTimeoutSec = kMaxWatchdogTimeoutSec;
        static constexpr bool WatchdogTimeoutIsValid(uint32_t timeout_sec) {
            return timeout_sec == 0 || (timeout_sec >= kMinWatchdogTimeoutSec && timeout_sec <= kMaxWatchdogTimeoutSec);
        }
        /** The nearest valid timeout. 0 (off) stays 0. */
        static constexpr uint32_t ClampWatchdogTimeoutSec(uint32_t timeout_sec) {
            if (WatchdogTimeoutIsValid(timeout_sec)) return timeout_sec;
            return timeout_sec < kMinWatchdogTimeoutSec ? kMinWatchdogTimeoutSec : kMaxWatchdogTimeoutSec;
        }
        // AT+FILTER_DISTANCE_NM, in tenths of a nautical mile.
        static constexpr uint32_t kDefaultFilterDistanceDeciNm = 1000;  // 100.0 nm.
        static constexpr uint32_t kMinFilterDistanceDeciNm = 1;         // 0.1 nm.
        static constexpr uint32_t kMaxFilterDistanceDeciNm = 100000;    // 10,000.0 nm.
        // AT+FILTER_ALTITUDE_FT defaults: off, with 0 to 10,000 ft ready for range mode.
        static constexpr int32_t kDefaultFilterAltitudeAFt = 0;
        static constexpr int32_t kDefaultFilterAltitudeBFt = 10000;
        // NOTE: Lengths do not include null terminator.
        static constexpr uint16_t kHostnameMaxLen = 32;
        // For settings struct backwards compatibility. ESP IDF can't handle the full length SSID and password, so length was reduced.
        static constexpr uint16_t kWiFiSSIDMaxLen = 31;
        static constexpr uint16_t kWiFiPasswordMaxLen = 63;
        static constexpr uint16_t kWiFiMaxNumClients = 6;
        // Stored WiFi station networks: core_network_settings holds the first, wifi_sta_extra_networks the rest.
        static constexpr uint16_t kWiFiSTAMaxNumNetworks = 3;
        static constexpr uint16_t kWiFiSTANumExtraNetworks = kWiFiSTAMaxNumNetworks - 1;
        static constexpr uint32_t kDefaultCommsUARTBaudrate = 115200;
        // A u-blox MAX-M10 is commanded to the GNSS UART rate; other receivers must be set to their module's rate.
        static constexpr uint32_t kDefaultGNSSUARTBaudrate = 921600;
        // Before settings v21 the default was 9600, so a MAX-M10 left at 9600 moves to the new default on upgrade.
        static constexpr uint32_t kOldDefaultGNSSUARTBaudrate = 9600;
        // GNSS UART range: the MAX-M10's slowest rate up to the fastest our RX interrupt keeps up with under load.
        static constexpr uint32_t kMinGNSSUARTBaudrate = 4800;
        static constexpr uint32_t kMaxGNSSUARTBaudrate = 921600;
        // Open Drone ID UAS ID / Operator ID string length (ODID_ID_SIZE in opendroneid.h).
        static constexpr uint16_t kRemoteIDIDMaxLen = 20;
        static constexpr uint16_t kMaxNumFeeds = 10;
        static constexpr uint16_t kFeedURIMaxNumChars = 63;
        static constexpr uint16_t kFeedUUIDNumBytes = UUID::kNumBytes;
        static constexpr uint16_t kMQTTUsernameMaxLen = 31;
        static constexpr uint16_t kMQTTPasswordMaxLen = 63;
        static constexpr uint16_t kMQTTTopicPrefixMaxLen = 31;
        static constexpr uint16_t kMQTTWebSocketPathMaxLen = 31;
        static constexpr uint8_t kMQTTMaxQoS = 2;
        static constexpr uint16_t kIPAddrStrLen = 16;   // XXX.XXX.XXX.XXX (does not include null terminator)
        static constexpr uint16_t kMACAddrStrLen = 18;  // XX:XX:XX:XX:XX:XX (does not include null terminator)
        static constexpr uint16_t kMACAddrNumBytes = 6;
        static constexpr uint16_t kNTPServerMaxLen = 63;
        static constexpr uint16_t kSwarmServerMaxLen = 63;
        static constexpr uint16_t kSwarmTokenMaxLen = 63;
        static constexpr const char* kDefaultSwarmServer = "https://adsbee.aero";

        /**
         * Core Network Settings struct is used for storing network settings that should remain unchanged through most
         * firmware updates. This allows re-establishing network connectivity with an ADSBee to restore remaining
         * settings via AT commands after a software upgrade changes other parts of the settings struct or associated
         * code.
         */
        struct CoreNetworkSettings {
            // ESP32 settings
            bool esp32_enabled = true;

            char hostname[kHostnameMaxLen + 1];

            bool wifi_ap_enabled = true;
            uint8_t wifi_ap_channel = 1;
            // SSID and password array lengths adjusted to maintain settings struct size.
            char wifi_ap_ssid[kWiFiSSIDMaxLen + 2];
            char wifi_ap_password[kWiFiPasswordMaxLen + 2];

            bool wifi_sta_enabled = false;
            char wifi_sta_ssid[kWiFiSSIDMaxLen + 2];
            char wifi_sta_password[kWiFiPasswordMaxLen + 2];

            bool ethernet_enabled = false;

            uint32_t crc32 = 0;

            CoreNetworkSettings() {
                // Clear out the strings so that checksum calculation is consistent.
                memset(hostname, '\0', sizeof(hostname));
                memset(wifi_ap_ssid, '\0', sizeof(wifi_ap_ssid));
                memset(wifi_ap_password, '\0', sizeof(wifi_ap_password));
                memset(wifi_sta_ssid, '\0', sizeof(wifi_sta_ssid));
                memset(wifi_sta_password, '\0', sizeof(wifi_sta_password));

                strncpy(hostname, "ADSBee1090",
                        sizeof(hostname));  // Default hostname, will be overridden when DeviceInfo is set.
            }

            uint32_t CalculateCRC32() {
                // Don't calculate checksum including the crc32 field itself, silly.
                return crc32_ieee_802_3((uint8_t*)this, sizeof(CoreNetworkSettings) - sizeof(crc32));
            }

            /**
             * Updates the CRC32. Should be called before saving.
             */
            void UpdateCRC32() { crc32 = CalculateCRC32(); }

            /**
             * Checks whether the calculated CRC32 matches the value that was stored. Should be used to check whether
             * the core network settings can be applied.
             */
            bool IsValid() {
                uint32_t calculated_crc32 = CalculateCRC32();
                return calculated_crc32 == crc32;
            }
        };

        struct WiFiNetwork {
            char ssid[kWiFiSSIDMaxLen + 2];  // Empty means the slot is unused.
            char password[kWiFiPasswordMaxLen + 2];
        };

        // The one MQTT broker that every feed with kFeedTransportMQTT publishes to (AT+MQTT).
        struct MQTTBroker {
            char host[kFeedURIMaxNumChars + 1];  // Empty: MQTT feeds stay disconnected.
            uint16_t port;
            bool tls;     // Encrypt, and check the broker's certificate against the built-in CA bundle.
            uint8_t qos;  // MQTT quality of service of published messages, 0-2.
            MQTTTransport transport;
            char username[kMQTTUsernameMaxLen + 1];  // Empty connects without credentials.
            char password[kMQTTPasswordMaxLen + 1];
            char topic_prefix[kMQTTTopicPrefixMaxLen + 1];        // Empty means "adsbee".
            char websocket_path[kMQTTWebSocketPathMaxLen + 1];  // Empty means "/mqtt".
        };

        uint32_t settings_version = kSettingsVersion;

        CoreNetworkSettings core_network_settings;

        // ADSBee settings
        bool r1090_rx_enabled = true;
        int tl_offset_mv = kDefaultTLOffsetMV;
        bool r1090_bias_tee_enabled = false;
        uint32_t watchdog_timeout_sec = kDefaultWatchdogTimeoutSec;
        bool led_enabled = true;  // Set to false to disable all hardware status/activity LEDs.
        bool feeds_enabled = true;  // Master switch: set to false to disable all outbound network feeds. Overrides
                                    // per-feed feed_is_active[].
        bool gnss_enabled = false;
        GNSSReceiverType gnss_receiver_type = kGNSSReceiverNone;
        bool gnss_notify = false;
        SubGHzSupply subg_supply = kDefaultSubGHzSupply;  // Set by pico bsp.hh

        // CommunicationsManager settings
        LogLevel log_level = LogLevel::kWarnings;
        ReportingProtocol reporting_protocols[SerialInterface::kNumSerialInterfaces] = {
            ReportingProtocol::kNoReports,  // Console
            ReportingProtocol::kNoReports,  // Comms UART
            ReportingProtocol::kNoReports   // GNSS UART
        };
        uint32_t baud_rates[SerialInterface::kNumSerialInterfaces] = {
            0,                          // Console (virtual COM port)
            kDefaultCommsUARTBaudrate,  // Comms UART
            kDefaultGNSSUARTBaudrate    // GNSS UART
        };

        // Sub-GHz settings
        EnableState subg_enabled = EnableState::kEnableStateEnabled;  // High impedance state by default.
        bool subg_rx_enabled = true;
        bool subg_bias_tee_enabled = false;
        SubGHzRadioMode subg_mode = SubGHzRadioMode::kSubGHzRadioModeUATRx;  // Default to UAT mode (978MHz receiver).

        // Remote ID (Broadcast Drone ID, ASTM F3411) receive settings. EXPERIMENTAL: not yet a stable part of the
        // system, and these settings may change. Reception happens on the ESP32 over BLE/WiFi; see
        // firmware/adsbee_1090/esp/main/remote_id/. Which transports actually run also depends on the hardware build and
        // the WiFi/ethernet state (the ESP32 reports the live state back via ESP32DeviceStatus::remote_id_status).
        bool remote_id_rx_enabled = false;  // Master enable for Remote ID reception. Off by default.
        // Bitmask of RemoteIDTransport values the user wants enabled (subject to the constraints above).
        uint8_t remote_id_transports = SettingsManager::kRemoteIDTransportBLE4 |
                                       SettingsManager::kRemoteIDTransportBLE5Long |
                                       SettingsManager::kRemoteIDTransportWiFiBeacon;

        // Remote ID transmit settings. EXPERIMENTAL: not yet a stable part of the system, and these settings may
        // change. The ADSBee can act as a Broadcast Remote ID transmitter, either as a bench test transmitter for
        // checking Remote ID receiver performance, or mounted on a drone as a combined ADS-B receiver and Remote ID
        // transmitter. Transmission uses the same radios as reception and needs no WiFi AP/STA.
        // The transmitted UA position comes from rx_position (AT+RX_POSITION), but ONLY from the sources that describe
        // this device: kPositionSourceFixed (a bench transmitter's entered coordinate) and kPositionSourceGNSS (this
        // device's own fix). The aircraft-derived sources carry a *received* aircraft's position and are never
        // transmitted -- see RxPosition::MayBeTransmittedAsOwnPosition.
        bool remote_id_tx_enabled = false;  // Master enable for Remote ID transmission. Off by default.
        // Bitmask of RemoteIDTransport values to advertise on. All methods by default so the device is useful as a
        // test transmitter against any receiver; narrow it to test one method at a time.
        uint8_t remote_id_tx_transports = SettingsManager::kRemoteIDTransportBLE4 |
                                          SettingsManager::kRemoteIDTransportBLE5Long |
                                          SettingsManager::kRemoteIDTransportWiFiBeacon;
        // ODID_idtype_t: 1 = serial number (ANSI/CTA-2063-A), 2 = CAA registration, 3 = UTM UUID, 4 = session ID.
        uint8_t remote_id_tx_uas_id_type = 1;
        // ODID_uatype_t: 1 = aeroplane, 2 = helicopter/multirotor, ... 15 = other.
        uint8_t remote_id_tx_ua_type = 2;
        // UAS ID (serial / registration) advertised in the Basic ID message. Empty means "derive from this device's
        // serial number at runtime" so the unit is a usable test transmitter with no configuration.
        char remote_id_tx_uas_id[kRemoteIDIDMaxLen + 1];
        // Operator ID advertised in the Operator ID message. Empty means the message is not transmitted.
        char remote_id_tx_operator_id[kRemoteIDIDMaxLen + 1];

        // Feed settings
        char feed_uris[kMaxNumFeeds][kFeedURIMaxNumChars + 1];
        uint16_t feed_ports[kMaxNumFeeds];
        bool feed_is_active[kMaxNumFeeds];
        ReportingProtocol feed_protocols[kMaxNumFeeds];
        uint8_t feed_uuids[kMaxNumFeeds][kFeedUUIDNumBytes];  // UUIDs, MSB first.

        // MAVLINK settings
        uint8_t mavlink_system_id = 1;
        uint8_t mavlink_component_id = 156;  // Default to MAV_COMP_ID_ADSB (156).

        // Receiver position settings
        RxPosition rx_position;

        // Network settings outside CoreNetworkSettings (which must keep its layout).
        IPMode ip_mode = kIPModeDual;

        // WiFi station networks 2 and up. The station joins the strongest stored network in range.
        WiFiNetwork wifi_sta_extra_networks[kWiFiSTANumExtraNetworks];

        // Opt-in: the ESP32 checks adsbee.aero for firmware and installs what it recommends. Off by default.
        bool auto_update_enabled = false;

        // Distance filter (AT+FILTER_DISTANCE_NM). When enabled, aircraft known to be farther than
        // filter_distance_deci_nm tenths of a nautical mile from the receiver are left out of aircraft reports (aircraft
        // JSON, the web UI's list and map, GDL90, MAVLink, CSBee). Raw packets (Raw, Beast, MLAT and every feed of them)
        // are never filtered. Aircraft at an unknown distance are always kept. filter_distance_enabled sits in what was
        // auto_update_enabled's tail padding.
        bool filter_distance_enabled = false;
        uint32_t filter_distance_deci_nm = kDefaultFilterDistanceDeciNm;

        /**
         * The distance filter as Aircraft::IsBeyondDistance() takes it.
         * @retval Filter distance in meters, or 0 when the filter is off.
         */
        inline uint32_t FilterDistanceMeters() const {
            return filter_distance_enabled ? DeciNmToMeters(filter_distance_deci_nm) : 0;
        }
        // Feed settings added after the first feed fields.
        FeedTransport feed_transports[kMaxNumFeeds];
        MQTTBroker mqtt_broker;
        // ASTERIX data source identifier (I021/010, I023/010): System Area Code and System Identification Code.
        uint8_t asterix_sac = 0;
        uint8_t asterix_sic = 0;

        // Network Time Protocol server the ESP32 sets its clock from while an output uses ASTERIX.
        char ntp_server[kNTPServerMaxLen + 1];

        // Altitude filter (AT+FILTER_ALTITUDE_FT=<mode>,<a>,<b>), an AltitudeFilterMode with its arguments in feet.
        // Leaves aircraft outside the selected altitudes out of the same aircraft reports as the distance filter.
        // Aircraft with no known altitude are always kept. filter_altitude_mode sits in what was ntp_server's tail
        // padding.
        uint8_t filter_altitude_mode = kAltitudeFilterOff;
        int32_t filter_altitude_a_ft = kDefaultFilterAltitudeAFt;
        int32_t filter_altitude_b_ft = kDefaultFilterAltitudeBFt;

        // Swarm reporting (AT+SWARM): the ESP32 posts range and reception stats to a swarm server. Off by default.
        bool swarm_enabled = false;
        char swarm_server[kSwarmServerMaxLen + 1];  // Base URL, e.g. https://adsbee.aero.
        char swarm_token[kSwarmTokenMaxLen + 1];    // Enroll token from the swarm account.

        // DHCP or static IPv4 per interface (AT+ETHERNET_IP=IPV4,..., AT+WIFI_STA_IP=IPV4,...). Not used in kIPModeIPv6.
        IPv4Config ethernet_ipv4;
        IPv4Config wifi_sta_ipv4;
        // AUTO (SLAAC) or static IPv6 per interface (AT+ETHERNET_IP=IPV6,..., AT+WIFI_STA_IP=IPV6,...). Not used in
        // kIPModeIPv4.
        IPv6Config ethernet_ipv6;
        IPv6Config wifi_sta_ipv6;

        // Bluetooth LE output (AT+BLE_OUTPUT), a BLEOutputMode. Off by default. New in v21, in v20's tail padding.
        BLEOutputMode ble_output_mode = kBLEOutputOff;

        /**
         * Default constructor.
         */
        /**
         * Every feed's default UUID: the one derived from the device's receiver ID
         * (DeviceInfo::GetDeviceFeedUUID()), which whereplane.xyz accepts. A random UUID only on request
         * (AT+FEED_RECEIVER_ID=<index>,NEW).
         */
        void SetDeviceFeedUUIDs(const DeviceInfo& device_info) {
            for (uint16_t i = 0; i < kMaxNumFeeds; i++) device_info.GetDeviceFeedUUID(feed_uuids[i]);
        }

        Settings() {
            // Remote ID transmit identity strings default to empty: an empty UAS ID means "derive from this device's
            // serial number at runtime" (see the Remote ID transmitter), and an empty operator ID suppresses the
            // Operator ID message.
            memset(remote_id_tx_uas_id, '\0', sizeof(remote_id_tx_uas_id));
            memset(remote_id_tx_operator_id, '\0', sizeof(remote_id_tx_operator_id));
            memset(wifi_sta_extra_networks, '\0', sizeof(wifi_sta_extra_networks));
            memset(&mqtt_broker, '\0', sizeof(mqtt_broker));
            mqtt_broker.port = kDefaultMQTTPort;
            memset(ntp_server, '\0', sizeof(ntp_server));
            strncpy(ntp_server, "pool.ntp.org", kNTPServerMaxLen);
            memset(swarm_server, '\0', sizeof(swarm_server));
            strncpy(swarm_server, kDefaultSwarmServer, kSwarmServerMaxLen);
            memset(swarm_token, '\0', sizeof(swarm_token));

#ifdef ON_PICO
            DeviceInfo device_info;
            if (GetDeviceInfo(device_info) && device_info.PartCodeIsValid()) {
                // If able to load a valid part code from EEPROM, use the last 16 characters in the part code as part
                // of the WiFi SSID.
                device_info.GetDefaultSSID(core_network_settings.wifi_ap_ssid);
                // Reuse the WiFi SSID as the hostname.
                strncpy(core_network_settings.hostname, core_network_settings.wifi_ap_ssid, 32);
                snprintf(core_network_settings.wifi_ap_password, kWiFiPasswordMaxLen, "yummyflowers");
            }

            core_network_settings.wifi_ap_channel =
                (get_rand_32() % 3) * 5 + 1;  // Randomly select a non-overlapping channel on 2.4GHz (1, 6, 11).
#endif

            for (uint16_t i = 0; i < kMaxNumFeeds; i++) {
                memset(feed_uris[i], '\0', kFeedURIMaxNumChars + 1);
                feed_ports[i] = 0;
                feed_is_active[i] = false;
                feed_protocols[i] = kNoReports;
                feed_transports[i] = kFeedTransportTCP;
            }
#ifdef ON_PICO
            SetDeviceFeedUUIDs(device_info);
#else
            // The ESP32 gets the RP2040's.
            memset(feed_uuids, 0, sizeof(feed_uuids));
#endif

            // Set default feed URIs.
            // adsb.fi: feed.adsb.fi:30004, Beast
            strncpy(feed_uris[kMaxNumFeeds - 1], "feed.adsb.fi", kFeedURIMaxNumChars);
            feed_uris[kMaxNumFeeds - 1][kFeedURIMaxNumChars] = '\0';
            feed_ports[kMaxNumFeeds - 1] = 30004;
            feed_is_active[kMaxNumFeeds - 1] = true;
            feed_protocols[kMaxNumFeeds - 1] = kBeastNoUAT;
            // airplanes.live: feed.airplanes.live:30004, Beast
            strncpy(feed_uris[kMaxNumFeeds - 2], "feed.airplanes.live", kFeedURIMaxNumChars);
            feed_uris[kMaxNumFeeds - 2][kFeedURIMaxNumChars] = '\0';
            feed_ports[kMaxNumFeeds - 2] = 30004;
            feed_is_active[kMaxNumFeeds - 2] = true;
            feed_protocols[kMaxNumFeeds - 2] = kBeastNoUAT;
            // adsb.lol: feed.adsb.lol:30004, Beast
            strncpy(feed_uris[kMaxNumFeeds - 3], "feed.adsb.lol", kFeedURIMaxNumChars);
            feed_uris[kMaxNumFeeds - 3][kFeedURIMaxNumChars] = '\0';
            feed_ports[kMaxNumFeeds - 3] = 30004;
            feed_is_active[kMaxNumFeeds - 3] = true;
            feed_protocols[kMaxNumFeeds - 3] = kBeastNoUAT;
            // whereplane.xyz: feed.whereplane.xyz:30004, Beast
            strncpy(feed_uris[kMaxNumFeeds - 4], "feed.whereplane.xyz", kFeedURIMaxNumChars);
            feed_uris[kMaxNumFeeds - 4][kFeedURIMaxNumChars] = '\0';
            feed_ports[kMaxNumFeeds - 4] = 30004;
            feed_is_active[kMaxNumFeeds - 4] = true;
            feed_protocols[kMaxNumFeeds - 4] = kBeast;
        }
    };

    // Maximum number of sinks that can be passed to CommsManager::UpdateReporting() in a single call:
    // serial interfaces on the Pico, IP feeds on the ESP32. Per-protocol sink arrays are sized with this.
    static constexpr uint16_t kMaxNumReportSinks = Settings::kMaxNumFeeds > SerialInterface::kNumSerialInterfaces
                                                       ? Settings::kMaxNumFeeds
                                                       : SerialInterface::kNumSerialInterfaces;

    // This struct contains device information that should persist across firmware upgrades.
    struct DeviceInfo {
        // NOTE: Lengths do not include null terminator.
        static constexpr uint16_t kPartCodeLen = 26;  // NNNNNNNNNR-YYYYMMDD-VVXXXX (not counting end of string char).
        static constexpr uint16_t kPartCodePartNumberLen = 9;  // Not counting rev letter or end of string char.
        static constexpr uint16_t kOTAKeyMaxLen = 128;
        static constexpr uint16_t kNumOTAKeys = 2;

        uint32_t device_info_version = kDeviceInfoVersion;
        char part_code[kPartCodeLen + 1];
        char ota_keys[kNumOTAKeys][kOTAKeyMaxLen + 1];

        enum ADSBeePartNumber : uint32_t {
            // WARNING: These can't have a leading 0, or they will be encoded as octal and not decimal!
            kPNADSBee1090 = 10240002,                  // ADSBee 1090
            kPNADSBee1090U = 10250002,                 // ADSBee 1090U
            kPNADSBee1090UIndoorPoEFeeder = 40250002,  // ADSBee 1090U Indoor PoE Feeder
            kPNADSBeem1090 = 10250007,                 // ADSBee m1090
            kPNADSBeem1090EvalBoard = 10250013,        // ADSBee m1090 Eval Board
            kPNGS3MPoE = 40250001,                     // GS3M PoE
            kPNADSBeeWinglet = 10260008,               // ADSBee Winglet
        };

        enum ADSBee1090RFFrontendVersion : uint8_t {
            kADSBee1090RFFrontendV1 = 1,  // Original RF frontend used through ADSBee 1090U rev C.
            kADSBee1090RFFrontendV2 = 2,  // Revised FAST net filter resistor to 5.1kOhms.
            kADSBee1090RFFrontendV3 =
                3,  // Added schottky diode between FAST and LEVEL nets for improved pulse shaping.
        };

        /**
         * Default constructor.
         */
        DeviceInfo() {
            memset(part_code, '\0', kPartCodeLen + 1);
            for (uint16_t i = 0; i < kNumOTAKeys; i++) {
                memset(ota_keys[i], '\0', kOTAKeyMaxLen + 1);
            }
        }

        /**
         * Checks that the part code looks like NNNNNNNNNR-YYYYMMDD-VVXXXX. A blank (erased, 0xFF) or partly
         * written part code must not be used to build names.
         */
        bool PartCodeIsValid() const {
            for (uint16_t i = 0; i < kPartCodeLen; i++) {
                const char c = part_code[i];
                const bool ok = (i == 10 || i == 19) ? c == '-'
                                : (i == kPartCodePartNumberLen) ? (c >= 'A' && c <= 'Z')
                                : (i >= 20) ? ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z'))
                                            : (c >= '0' && c <= '9');
                if (!ok) return false;
            }
            return true;
        }

        static constexpr uint16_t kDefaultSSIDLenChars = 24;  // ADSBee1090-YYYMMDDVVXXXX
        /**
         * Writes a default value for a network SSID to a buffer. The buffer must be at least kDefaultSSIDLenChars+1 so
         * that there is space for an end of string character. This default network SSID value is intended to not
         * conflict with any other ADSBee devices or future Pants for Birds products.
         * @param[out] buf Buffer to write the network SSID to.
         */
        void GetDefaultSSID(char* buf) {
            memcpy(buf, "ADSBee1090-", 11);       // [0:10] ADSBee1090-
            memcpy(buf + 11, part_code + 12, 7);  // [11:17] YYYMMDD
            memcpy(buf + 18, part_code + 20, 6);  // [18:23] VVXXXX
            buf[kDefaultSSIDLenChars] = '\0';
        }

        /**
         * Writes this device's receiver ID, 8 bytes: 0xBE 0xE0, then the Base-10
         * integer YYYMMDDVVXXXX from the part code in 6 bytes, MSB first. Unique per ADSBee 1090.
         * @param[out] buf At least 8 bytes.
         */
        void GetReceiverID(uint8_t* buf) const {
            buf[0] = 0xBE;
            buf[1] = 0xE0;
            char uid_digits[14];                        // YYYMMDDVVXXXX
            memcpy(uid_digits, part_code + 12, 7);      // YYYMMDD
            memcpy(uid_digits + 7, part_code + 20, 6);  // VVXXXX
            uid_digits[13] = '\0';
            // log2(10^13) = 43.18, so we need 44 (6 Bytes) bits to store the UID.
            uint64_t uid_value = strtoull(uid_digits, nullptr, 10);
            for (uint16_t i = 0; i < 6; i++) {
                buf[2 + i] = (uid_value >> (8 * (5 - i))) & 0xFF;
            }
        }

        /**
         * Writes this device's feed UUID, the default of every feed: the receiver ID (GetReceiverID()) twice
         * (bee0xxxx-xxxx-xxxx-bee0-xxxxxxxxxxxx).
         * @param[out] buf At least UUID::kNumBytes bytes.
         */
        void GetDeviceFeedUUID(uint8_t* buf) const {
            uint8_t receiver_id[UUID::kReceiverIDNumBytes];
            GetReceiverID(receiver_id);
            UUID::FromReceiverID(receiver_id, buf);
        }

        /**
         * Unix time in ms of the manufacturing date in the part code (00:00 UTC).
         * @retval Time, or 0 if the part code is not valid.
         */
        uint64_t GetManufactureDateUnixMs() const {
            if (!PartCodeIsValid()) return 0;
            char digits[9];
            memcpy(digits, part_code + 11, 8);  // YYYYMMDD
            digits[8] = '\0';
            uint32_t ymd = strtoul(digits, nullptr, 10);
            uint32_t year = ymd / 10000, month = ymd / 100 % 100, day = ymd % 100;
            if (year < 1970 || month < 1 || month > 12 || day < 1 || day > 31) return 0;
            return static_cast<uint64_t>(UUID::DaysFromCivil(year, month, day)) * UUID::kMsPerDay;
        }

        static constexpr uint64_t kSerialNumberInvalid = UINT64_MAX;
        /**
         * Device serial number: the integer YYYMMDDVVXXXX from the part code, the same value as the last 6 Bytes of the
         * receiver ID (GetReceiverID()).
         * @retval Serial number, or kSerialNumberInvalid if the part code is not valid (unprovisioned board).
         */
        uint64_t GetSerialNumber() {
            if (!PartCodeIsValid()) return kSerialNumberInvalid;
            uint8_t uid[8];
            GetReceiverID(uid);
            uint64_t serial = 0;
            for (uint16_t i = 2; i < 8; i++) serial = (serial << 8) | uid[i];
            return serial;
        }

        /**
         * Product name for a part number, at most 16 characters (the ForeFlight ID message's long device name).
         * @param[in] part_number Part number from GetPartNumber().
         * @retval Product name, or "ADSBee" for an unknown part number.
         */
        static const char* ProductName(uint32_t part_number) {
            switch (part_number) {
                case kPNADSBee1090:
                    return "ADSBee 1090";
                case kPNADSBee1090U:
                    return "ADSBee 1090U";
                case kPNADSBee1090UIndoorPoEFeeder:
                    return "ADSBee 1090U PoE";
                case kPNADSBeem1090:
                    return "ADSBee m1090";
                case kPNADSBeem1090EvalBoard:
                    return "ADSBee m1090 EVB";
                case kPNGS3MPoE:
                    return "GS3M PoE";
                case kPNADSBeeWinglet:
                    return "ADSBee Winglet";
            }
            return "ADSBee";
        }

        /**
         * Extracts the part number and revision from the part code.
         * @retval Part number as an integer.
         */
        uint32_t GetPartNumber() {
            char part_number_buf[kPartCodePartNumberLen + 1] = {0};
            memcpy(part_number_buf, part_code, kPartCodePartNumberLen);
            return strtoul(
                part_number_buf, nullptr,
                10);  // Convert part number to integer (read part code string as base 10, without the rev letter).
        }

        /**
         * Extracts the part revision character from the part code.
         * @retval Character representing the part revision.
         */
        char GetPartRev() { return part_code[kPartCodePartNumberLen]; }

        /**
         * Determines the RF frontend version based on the part number and revision. This is used to tune PIO behavior
         * based on the analog response of the 1090MHz RF receiver frontend.
         * @retval ADSBee1090RFFrontendVersion enum value representing the RF frontend version.
         */
        inline ADSBee1090RFFrontendVersion GetRFFrontendVersion() {
            uint32_t part_number = GetPartNumber();
            char part_rev = GetPartRev();
            switch (part_number) {
                case kPNADSBee1090:
                    return kADSBee1090RFFrontendV1;
                    break;
                case kPNADSBee1090U:
                    if (part_rev <= 'D') {
                        return kADSBee1090RFFrontendV1;
                    } else if (part_rev == 'E') {
                        return kADSBee1090RFFrontendV2;
                    } else {
                        return kADSBee1090RFFrontendV3;
                    }
                    break;
                case kPNGS3MPoE:
                    if (part_rev <= 'E') {
                        return kADSBee1090RFFrontendV2;
                    } else {
                        return kADSBee1090RFFrontendV3;
                    }
                    break;
                case kPNADSBeem1090:
                    if (part_rev == 'A') {
                        return kADSBee1090RFFrontendV1;
                    } else {
                        return kADSBee1090RFFrontendV3;
                    }
                    break;
                case kPNADSBeem1090EvalBoard:
                    if (part_rev <= 'B') {
                        return kADSBee1090RFFrontendV2;
                    } else {
                        return kADSBee1090RFFrontendV3;
                    }
                    break;
                case kPNADSBeeWinglet:
                    return kADSBee1090RFFrontendV3;
                    break;
            }
            // Default to V1 for unknown part numbers, since that's the most common and safest assumption.
            return kADSBee1090RFFrontendV1;
        }
    };

    // What the ESP32 needs to authenticate with the adsbee.aero firmware service. The RP2040 sends it on request
    // (ObjectDictionary::kAddrDeviceIdentity).
    struct __attribute__((packed)) DeviceIdentity {
        static constexpr uint16_t kUniqueIDNumBytes = 8;
        uint8_t unique_id[kUniqueIDNumBytes] = {0};  // RP2040 flash unique ID.
        char part_code[DeviceInfo::kPartCodeLen + 1] = {0};
        char ota_keys[DeviceInfo::kNumOTAKeys][DeviceInfo::kOTAKeyMaxLen + 1] = {{0}};
    };

    /**
     * Fills in the device identity: on the RP2040 from the flash unique ID and the stored device info, on the ESP32
     * from what the RP2040 sent (SetDeviceIdentity()).
     * @retval True if device info was available.
     */
    static bool GetDeviceIdentity(DeviceIdentity& identity);
#ifdef ON_ESP32
    /**
     * Stores a bounds-checked chunk of the device identity the RP2040 sent (ObjectDictionary::SetBytes()). On the ESP32
     * GetDeviceInfo() and GetDeviceIdentity() read it instead of flash.
     */
    static void SetDeviceIdentity(const uint8_t* buf, uint16_t buf_len, uint16_t offset);
#endif

    /**
     * Applies internal settings to the relevant objects. This is only used after the settings struct has been
     * updated by loading it from EEPROM or by overwriting it via the coprocessor SPI bus.
     */
    bool Apply();

    /**
     * Helper function for reconstructing an AT command value for a given EnableState.
     * @param[in] state EnableState to convert to a string.
     * @retval String representation of the EnableState, as it would be used in an AT command.
     */
    static inline const char* EnableStateToATValueStr(EnableState state) {
        switch (state) {
            case kEnableStateExternal:
                return "EXTERNAL";
            case kEnableStateEnabled:
                return "1";
            case kEnableStateDisabled:
                return "0";
            default:
                return "?";
        }
    }

    // "ip,netmask,gateway,dns1,dns2" at most.
    static constexpr uint16_t kIPv4ConfigStrMaxLen = (IPv4Config::kAddrStrMaxLen + 1) * (3 + IPv4Config::kNumDNSServers);

    /**
     * Writes an IPv4 configuration as AT+ETHERNET_IP / AT+WIFI_STA_IP arguments after IPV4: "DHCP", or
     * "<ip>,<netmask>,<gateway>,<dns1>,<dns2>" with empty fields for unset addresses.
     * @retval snprintf's return value.
     */
    static int FormatIPv4ConfigArgs(const IPv4Config& config, char* buf, size_t buf_len);

    // "addr/prefix,gateway,dns1,dns2" at most.
    static constexpr uint16_t kIPv6ConfigStrMaxLen = (IPv6Config::kAddrStrMaxLen + 1) * (2 + IPv6Config::kNumDNSServers) + 4;

    /**
     * Writes an IPv6 configuration as AT+ETHERNET_IP / AT+WIFI_STA_IP arguments after IPV6: "AUTO", or
     * "<addr>/<prefix>,<gateway>,<dns1>,<dns2>" with empty fields for unset addresses.
     * @retval snprintf's return value.
     */
    static int FormatIPv6ConfigArgs(const IPv6Config& config, char* buf, size_t buf_len);

    /**
     * Converts an IPMode to its AT command string. Returns "DUAL" for out-of-range values.
     */
    static inline const char* IPModeToStr(IPMode mode) {
        switch (mode) {
            case kIPModeIPv4:
                return "IPV4";
            case kIPModeIPv6:
                return "IPV6";
            case kIPModeDual:
            default:
                return "DUAL";
        }
    }

    /**
     * Parses an AT command IP mode string (IPV4, DUAL or IPV6, case-insensitive).
     * @retval True if `str` named a mode and `mode` was written.
     */
    static inline bool IPModeFromStr(const char* str, IPMode& mode) {
        for (uint8_t i = 0; i < kNumIPModes; i++) {
            if (strcasecmp(str, IPModeToStr(static_cast<IPMode>(i))) == 0) {
                mode = static_cast<IPMode>(i);
                return true;
            }
        }
        return false;
    }

    static inline const char* BLEOutputModeToStr(uint8_t mode) {
        switch (mode) {
            case kBLEOutputGDL90:
                return "GDL90";
            case kBLEOutputFLARMNMEA:
                return "FLARM_NMEA";
            case kBLEOutputOff:
            default:
                return "OFF";
        }
    }

    /**
     * Parses an AT command Bluetooth output mode string (OFF, GDL90 or FLARM_NMEA, case-insensitive).
     * @retval True if `str` named a mode and `mode` was written.
     */
    static inline bool BLEOutputModeFromStr(const char* str, BLEOutputMode& mode) {
        for (uint8_t i = 0; i < kNumBLEOutputModes; i++) {
            if (strcasecmp(str, BLEOutputModeToStr(i)) == 0) {
                mode = static_cast<BLEOutputMode>(i);
                return true;
            }
        }
        return false;
    }

    /**
     * Parses an AT command feed transport string (TCP, UDP or MQTT, case-insensitive).
     * @retval True if `str` named a transport and `transport` was written.
     */
    static inline bool FeedTransportFromStr(const char* str, FeedTransport& transport) {
        for (uint8_t i = 0; i < kNumFeedTransports; i++) {
            if (strcasecmp(str, kFeedTransportStrs[i]) == 0) {
                transport = static_cast<FeedTransport>(i);
                return true;
            }
        }
        return false;
    }

    /**
     * Used to retrieve device information, either directly from EEPROM or via interprocessor SPI bus.
     * @param[in] device_info DeviceInfo struct to set.
     * @retval True if device info was retrieved successfully, false otherwise.
     */
    static bool GetDeviceInfo(DeviceInfo& device_info);

#ifdef ON_PICO
    /**
     * Writes a new version 7 UUID for a feed. The RP2040 has no clock when it makes settings, so the timestamp is the
     * manufacturing date plus a random time of day.
     * @param[out] out kFeedUUIDNumBytes bytes.
     */
    static void NewFeedUUID(const DeviceInfo& device_info, uint8_t* out) {
        uint8_t random[UUID::kNumRandomBytes];
        const uint64_t r0 = get_rand_64(), r1 = get_rand_64();
        memcpy(random, &r0, sizeof(r0));
        memcpy(random + sizeof(r0), &r1, UUID::kNumRandomBytes - sizeof(r0));
        UUID::MakeV7(device_info.GetManufactureDateUnixMs() + (r1 >> 16) % UUID::kMsPerDay, random, out);
    }
#endif

    /**
     * Loads settings from EEPROM. Assumes settings are stored at address 0x0 and doesn't do any integrity check.
     * @retval True if succeeded, false otherwise.
     */
    bool Load();

    /**
     * Repairs values this firmware can't use: clamps enums to their range, normalizes bools to 0/1, NUL-terminates
     * char arrays, resets a zero UART baud rate to its default, clamps the watchdog timeout, and turns off
     * gnss_enabled with receiver type NONE. Recomputes the CoreNetworkSettings CRC only if it was valid before. Called
     * on every Load() path, because an out-of-range enum used as a table index crashes the RP2040 and ESP32 on every
     * boot, and the settings sector survives a reflash.
     * @retval True if anything was reset (caller should save), false otherwise.
     */
    bool Sanitize();

    /**
     * Print the settings in human-readable format.
     */
    void Print();

    /**
     * True for a hostname as units have it from the factory: ADSBee1090-YYYMMDDVVXXXX (DeviceInfo::GetDefaultSSID()).
     */
    static bool IsDefaultHostname(const char* hostname) {
        static constexpr char kPrefix[] = "ADSBee1090-";
        static constexpr size_t kPrefixLen = sizeof(kPrefix) - 1;
        return strncmp(hostname, kPrefix, kPrefixLen) == 0 && strlen(hostname) == DeviceInfo::kDefaultSSIDLenChars &&
               strspn(hostname + kPrefixLen, "0123456789") == DeviceInfo::kDefaultSSIDLenChars - kPrefixLen;
    }

    /**
     * Print the settings in AT command format. Used for dumping settings before a firmware update.
     */
    void PrintAT();

    /**
     * @retval True if the console, the comms UART or an active network feed reports the protocol.
     */
    static bool ProtocolInUse(const Settings& settings, ReportingProtocol protocol);

    /**
     * Takes a password as a string and fills a buffer with the corresponding number of asterix.
     * @param[in] password_buf Buffer to read the password from. Must be at least password_len+1 chars.
     * @param[out] redacted_password_buf Buffer to write the asterix to. Must be at least password_len+1 chars.
     * @param[in] buf_len Maximum allowable number of characteers in the password. Used to guard against falling off
     * the end of the string. Not used for actually finding ther number of asterix to print.
     */
    static inline void RedactPassword(char* password_buf, char* redacted_password_buf, uint16_t buf_len) {
        uint16_t password_len = MIN(strnlen(password_buf, buf_len), buf_len);
        memset(redacted_password_buf, '*', password_len);
        redacted_password_buf[password_len] = '\0';
    }

    /**
     * Saves settings to EEPROM. Stores settings at address 0x0 and performs no integrity check.
     * @retval True if succeeded, false otherwise.
     */
    bool Save();

    // Length of FeedUUIDToStr's output, not counting the null terminator.
    static constexpr uint16_t kFeedUUIDStrLen = UUID::kStrLen;

    /**
     * Prints a feed UUID in lower case (xxxxxxxx-xxxx-xxxx-xxxx-xxxxxxxxxxxx).
     * @param[out] buf At least kFeedUUIDStrLen + 1 chars.
     */
    static inline void FeedUUIDToStr(const uint8_t* uuid, char* buf) { UUID::ToStr(uuid, buf); }

    /**
     * Restores settings to factory default values.
     */
    void ResetToDefaults();

#ifdef ON_PICO
    /**
     * Used to write device information to EEPROM during manufacturing. Only available on the Pico since it's the
     * one with direct access to EEPROm over I2C.
     * @param[in] device_info Reference to a DeviceInfo struct with the information to set in EEPROM.
     * @retval True if device info was set successfully, false otherwise.
     */
    static bool SetDeviceInfo(const DeviceInfo& device_info);

    /**
     * Copies settings that other objects hold while running (receiver enables, baud rates, receiver position) into
     * the settings struct. Save() does this before writing.
     */
    void CollectLiveSettings();

    /**
     * Sends the settings struct to the ESP32 and CC1312 via SPI. Call this after changing values that need to be
     * propagated to coprocessors, like log level or bias tee settings.
     */
    bool SyncToCoprocessors();
#endif

    Settings settings;

   private:
};

extern SettingsManager settings_manager;

// Layout lock for the live Settings struct. Settings are stored as raw bytes (flash/EEPROM) and sent as raw bytes to the
// ESP32 and CC1312, so ANY change to the struct's layout -- adding, removing, reordering or resizing a field, or changing
// an enum's underlying type -- changes what older firmware and stored blobs mean.
//
// If one of these fails because you changed Settings:
//   1. Bump kSettingsVersion (and the firmware version, see scripts/check_version_sync.sh).
//   2. Freeze the PREVIOUS layout as a settings_vN snapshot in settings_versions.hh and add a MigrateVNToVN+1 step in
//      settings_migration.cpp (see the recipe at the top of settings_versions.hh).
//   3. Update the version and the numbers below to the new layout.
// Do not just edit the numbers. They hold on every target (host tests, RP2040, ESP32-S3, CC1312).
static_assert(kSettingsVersion == 22,
              "kSettingsVersion changed: update the Settings layout lock below to the new version's layout.");
static_assert(sizeof(SettingsManager::Settings) == 2044,
              "Settings layout changed without a kSettingsVersion bump and a migration. See the comment above.");
static_assert(alignof(SettingsManager::Settings) == 4, "Settings alignment changed. See the comment above.");
static_assert(sizeof(SettingsManager::Settings::CoreNetworkSettings) == 240,
              "CoreNetworkSettings layout changed. It must stay fixed so network settings survive any migration.");
static_assert(sizeof(SettingsManager::RxPosition) == 29, "RxPosition layout changed. See the comment above.");
static_assert(offsetof(SettingsManager::Settings, core_network_settings) == 4, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, led_enabled) == 260, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, feeds_enabled) == 261, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, gnss_notify) == 264, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, subg_supply) == 265, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, log_level) == 266, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, baud_rates) == 276, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, subg_mode) == 291, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, remote_id_tx_enabled) == 294, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, feed_uris) == 340, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, feed_protocols) == 1010, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, feed_uuids) == 1030, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, mavlink_system_id) == 1190, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, rx_position) == 1192, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, ip_mode) == 1221, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, wifi_sta_extra_networks) == 1222, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, auto_update_enabled) == 1418, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, filter_distance_enabled) == 1419, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, filter_distance_deci_nm) == 1420, "Settings layout changed. See above.");
static_assert(sizeof(SettingsManager::Settings::MQTTBroker) == 230, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, feed_transports) == 1424, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, mqtt_broker) == 1434, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, asterix_sac) == 1664, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, asterix_sic) == 1665, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, ntp_server) == 1666, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, filter_altitude_mode) == 1730, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, filter_altitude_a_ft) == 1732, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, filter_altitude_b_ft) == 1736, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, swarm_enabled) == 1740, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, swarm_server) == 1741, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, swarm_token) == 1805, "Settings layout changed. See above.");
static_assert(sizeof(IPv4Config) == 21, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, ethernet_ipv4) == 1869, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, wifi_sta_ipv4) == 1890, "Settings layout changed. See above.");
static_assert(sizeof(IPv6Config) == 66, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, ethernet_ipv6) == 1911, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, wifi_sta_ipv6) == 1977, "Settings layout changed. See above.");
static_assert(offsetof(SettingsManager::Settings, ble_output_mode) == 2043, "Settings layout changed. See above.");

#endif /* SETTINGS_HH_ */
