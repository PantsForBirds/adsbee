#include <cstdio>
#include <cstring>
#include <string>

#include "awb_test_utils.hh"
#include "geo_utils.hh"
#include "gtest/gtest.h"
#include "settings.hh"
#include "settings_migration.hh"

// Settings blobs written by each release's own Settings struct (settings_blobs/gen.cc), with a WiFi station, hostname,
// AP, Ethernet, a feed and a fixed receiver position configured. Main must keep all of them across an upgrade.

namespace {

struct ReleaseBlob {
    const char* release;
    uint32_t version;
    bool migratable;  // Versions older than SettingsMigrator::kOldestMigratableVersion keep only CoreNetworkSettings.
};

const ReleaseBlob kReleaseBlobs[] = {
    {"0.9.0-rc4", 10, false}, {"0.9.0-rc9", 11, false}, {"0.9.0-rc19", 12, true},
    {"0.9.0", 12, true},      {"0.9.1-rc2", 14, true},  {"0.9.1-rc6", 15, true},
    {"0.9.1-rc7", 17, true},  {"0.9.1-rc8", 18, true},  {"0.9.1-rc11", 19, true},
    {"0.10.0-rc1", 20, true},
};

// Reads a blob the way Load() does: sizeof(Settings) bytes, the tail past the old struct left as erased EEPROM.
bool ReadBlob(const char* release, uint8_t* buf, size_t buf_len) {
    std::string path = std::string(SETTINGS_BLOBS_DIR) + "/adsbee_1090-" + release + ".bin";
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) return false;
    memset(buf, 0xFF, buf_len);
    size_t n = fread(buf, 1, buf_len, f);
    fclose(f);
    return n > 0;
}

void ExpectCoreNetworkSettingsKept(SettingsManager::Settings::CoreNetworkSettings& cns) {
    EXPECT_TRUE(cns.IsValid());
    EXPECT_TRUE(cns.esp32_enabled);
    EXPECT_STREQ(cns.hostname, "attic-bee");
    EXPECT_TRUE(cns.wifi_sta_enabled);
    EXPECT_STREQ(cns.wifi_sta_ssid, "Bench Net 2.4G");
    EXPECT_STREQ(cns.wifi_sta_password, "correct horse battery staple");
    EXPECT_FALSE(cns.wifi_ap_enabled);
    EXPECT_EQ(cns.wifi_ap_channel, 6);
    EXPECT_STREQ(cns.wifi_ap_ssid, "ADSBee-AP-1234");
    EXPECT_STREQ(cns.wifi_ap_password, "apsecret99");
    EXPECT_TRUE(cns.ethernet_enabled);
}

}  // namespace

TEST(SettingsReleaseBlobs, EveryReleaseKeepsItsNetworkSettings) {
    for (const ReleaseBlob& r : kReleaseBlobs) {
        SCOPED_TRACE(r.release);
        static uint8_t raw[sizeof(SettingsManager::Settings)];
        ASSERT_TRUE(ReadBlob(r.release, raw, sizeof(raw)));
        uint32_t version;
        memcpy(&version, raw, sizeof(version));
        ASSERT_EQ(version, r.version);

        SettingsManager::Settings out;
        bool migrated = SettingsMigrator::Migrate(raw, sizeof(raw), version, out);
        ASSERT_EQ(migrated, r.migratable);
        if (!migrated) {
            // Load() resets to defaults and restores this block when its CRC checks out.
            SettingsManager::Settings stored;
            memcpy(&stored, raw, sizeof(stored));
            ExpectCoreNetworkSettingsKept(stored.core_network_settings);
            continue;
        }

        EXPECT_EQ(out.settings_version, kSettingsVersion);
        ExpectCoreNetworkSettingsKept(out.core_network_settings);
        EXPECT_FALSE(out.auto_update_enabled);  // Opt-in: off after every upgrade.
        EXPECT_EQ(out.ble_output_mode, SettingsManager::kBLEOutputOff);
        EXPECT_FALSE(out.uat_strict_timing);
        EXPECT_EQ(out.ip_mode, SettingsManager::kIPModeDual);
        EXPECT_FALSE(out.ethernet_ipv4.is_static);
        EXPECT_FALSE(out.wifi_sta_ipv4.is_static);
        EXPECT_EQ(ValidateIPv4Config(out.ethernet_ipv4), nullptr);
        EXPECT_EQ(ValidateIPv4Config(out.wifi_sta_ipv4), nullptr);
        for (uint16_t i = 0; i < SettingsManager::Settings::kWiFiSTANumExtraNetworks; i++) {
            EXPECT_STREQ(out.wifi_sta_extra_networks[i].ssid, "");
        }

        EXPECT_FALSE(out.r1090_rx_enabled);
        EXPECT_EQ(out.tl_offset_mv, 777);
        EXPECT_TRUE(out.r1090_bias_tee_enabled);
        EXPECT_EQ(out.watchdog_timeout_sec, 42u);
        EXPECT_EQ(static_cast<int>(out.log_level), 3);
        EXPECT_EQ(static_cast<int>(out.reporting_protocols[1]), 2);
        EXPECT_EQ(out.baud_rates[1], 921600u);
        // GNSS receiver type NONE: the stored GNSS baud stays (the default only moves for a u-blox MAX-M10).
        EXPECT_EQ(out.gnss_receiver_type, SettingsManager::kGNSSReceiverNone);
        EXPECT_EQ(out.baud_rates[2], 9600u);
        EXPECT_TRUE(out.feeds_enabled);
        EXPECT_STREQ(out.feed_uris[1], "feed.adsb.lol");
        EXPECT_EQ(out.feed_ports[1], 30004);
        EXPECT_TRUE(out.feed_is_active[1]);
        EXPECT_EQ(static_cast<int>(out.feed_protocols[1]), 5);
        EXPECT_EQ(out.feed_uuids[1][7], 0xA7);
        // 16-byte UUIDs since v22: the old 8 bytes twice, the UUID the feed already sent.
        for (int b = 0; b < 8; b++) EXPECT_EQ(out.feed_uuids[1][8 + b], out.feed_uuids[1][b]) << b;
        EXPECT_EQ(out.mavlink_system_id, 9);
        EXPECT_EQ(out.mavlink_component_id, 200);
        // Float degrees before v21, AWB since.
        EXPECT_EQ(out.rx_position.source, SettingsManager::RxPosition::kPositionSourceFixed);
        EXPECT_EQ(out.rx_position.latitude_awb, FloatDegToAWB(-34.603722f));
        EXPECT_EQ(out.rx_position.longitude_awb, FloatDegToAWB(-158.381592f));
        EXPECT_NEAR(AWBToDeg(out.rx_position.latitude_awb), -34.603722, 1e-6);
        EXPECT_NEAR(AWBToDeg(out.rx_position.longitude_awb), -158.381592, 1e-5);
    }
}

// The 0.10.0-rc1 blob with a u-blox MAX-M10 selected: its GNSS baud, 9600 (the old default), moves to the new default.
TEST(SettingsReleaseBlobs, MaxM10At9600MovesToNewGNSSBaudDefault) {
    static uint8_t raw[sizeof(SettingsManager::Settings)];
    ASSERT_TRUE(ReadBlob("0.10.0-rc1", raw, sizeof(raw)));
    raw[offsetof(SettingsManager::Settings, gnss_receiver_type)] = SettingsManager::kGNSSReceiverUBXMIA;
    SettingsManager::Settings out;
    ASSERT_TRUE(SettingsMigrator::Migrate(raw, sizeof(raw), 20, out));
    EXPECT_EQ(out.gnss_receiver_type, SettingsManager::kGNSSReceiverUBXMIA);
    EXPECT_EQ(out.baud_rates[2], SettingsManager::Settings::kDefaultGNSSUARTBaudrate);
    EXPECT_EQ(out.baud_rates[1], 921600u);
}
