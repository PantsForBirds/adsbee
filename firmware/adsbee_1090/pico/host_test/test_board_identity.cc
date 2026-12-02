#include <cstring>

#include "board_identity.hh"
#include "gtest/gtest.h"
#include "settings.hh"
#include "spi_coprocessor.hh"
#include "spi_coprocessor_packet.hh"

static constexpr char kWingletPartCode[] = "010260008B-20251201-000042";

static SettingsManager::DeviceIdentity FullIdentity() {
    SettingsManager::DeviceIdentity identity;
    for (uint16_t i = 0; i < SettingsManager::DeviceIdentity::kUniqueIDNumBytes; i++) identity.unique_id[i] = 0xA0 + i;
    strncpy(identity.part_code, kWingletPartCode, sizeof(identity.part_code) - 1);
    for (uint16_t i = 0; i < SettingsManager::DeviceInfo::kNumOTAKeys; i++) memset(identity.ota_keys[i], 'K', 16);
    return identity;
}

TEST(DeviceIdentity, KeyFreeLengthIsUniqueIDAndPartCode) {
    EXPECT_EQ(SettingsManager::kDeviceIdentityNoKeysLen,
              SettingsManager::DeviceIdentity::kUniqueIDNumBytes + SettingsManager::DeviceInfo::kPartCodeLen + 1);
    EXPECT_TRUE(SettingsManager::DeviceIdentityLenIsValid(sizeof(SettingsManager::DeviceIdentity)));
    EXPECT_TRUE(SettingsManager::DeviceIdentityLenIsValid(SettingsManager::kDeviceIdentityNoKeysLen));
    EXPECT_FALSE(SettingsManager::DeviceIdentityLenIsValid(0));
    EXPECT_FALSE(SettingsManager::DeviceIdentityLenIsValid(SettingsManager::kDeviceIdentityNoKeysLen - 1));
    EXPECT_FALSE(SettingsManager::DeviceIdentityLenIsValid(SettingsManager::kDeviceIdentityNoKeysLen + 1));
    EXPECT_FALSE(SettingsManager::DeviceIdentityLenIsValid(sizeof(SettingsManager::DeviceIdentity) - 1));
}

// What the RP2040 sends for a key-free request (SPICoprocessor::Write with request.len), decoded as the ESP32 does.
TEST(DeviceIdentity, KeyFreeWriteCarriesNoKeys) {
    SettingsManager::DeviceIdentity sent = FullIdentity();
    SPICoprocessorPacket::SCWritePacket packet;
    packet.cmd = ObjectDictionary::SCCommand::kCmdWriteToSlave;
    packet.addr = ObjectDictionary::Address::kAddrDeviceIdentity;
    packet.offset = 0;
    packet.len = SettingsManager::kDeviceIdentityNoKeysLen;
    memcpy(packet.data, &sent, packet.len);
    packet.PopulateCRC();

    SPICoprocessorPacket::SCWritePacket received_packet(packet.GetBuf(), packet.GetBufLenBytes());
    ASSERT_TRUE(received_packet.IsValid());
    ASSERT_TRUE(SettingsManager::DeviceIdentityLenIsValid(received_packet.offset + received_packet.len));
    // No key byte is on the wire.
    for (uint16_t i = 0; i < received_packet.len; i++) EXPECT_NE(received_packet.data[i], 'K');
    SettingsManager::DeviceIdentity received;
    memcpy(&received, received_packet.data, received_packet.len);
    EXPECT_EQ(memcmp(received.unique_id, sent.unique_id, sizeof(sent.unique_id)), 0);
    EXPECT_STREQ(received.part_code, kWingletPartCode);
    for (uint16_t i = 0; i < SettingsManager::DeviceInfo::kNumOTAKeys; i++) EXPECT_STREQ(received.ota_keys[i], "");
}

TEST(BoardIdentity, FromKeyFreeIdentity) {
    SettingsManager::DeviceIdentity received;  // Keys stay zero, as in a key-free reply.
    SettingsManager::DeviceIdentity full = FullIdentity();
    memcpy(&received, &full, SettingsManager::kDeviceIdentityNoKeysLen);

    ASSERT_TRUE(BoardIdentity::SetFromPartCode(received.part_code));
    SettingsManager::DeviceInfo device_info;
    strncpy(device_info.part_code, kWingletPartCode, SettingsManager::DeviceInfo::kPartCodeLen);
    EXPECT_TRUE(BoardIdentity::IsKnown());
    EXPECT_TRUE(BoardIdentity::IsWinglet());
    EXPECT_EQ(BoardIdentity::PartNumber(), SettingsManager::DeviceInfo::kPNADSBeeWinglet);
    EXPECT_EQ(BoardIdentity::PartRev(), 'B');
    EXPECT_EQ(BoardIdentity::SerialNumber(), device_info.GetSerialNumber());
    EXPECT_STREQ(BoardIdentity::PartCode(), kWingletPartCode);
    EXPECT_STREQ(BoardIdentity::ProductName(), "ADSBee Winglet");

    // An erased part code changes nothing.
    char erased[SettingsManager::DeviceInfo::kPartCodeLen + 1];
    memset(erased, 0xFF, SettingsManager::DeviceInfo::kPartCodeLen);
    erased[SettingsManager::DeviceInfo::kPartCodeLen] = '\0';
    EXPECT_FALSE(BoardIdentity::SetFromPartCode(erased));
    EXPECT_TRUE(BoardIdentity::IsWinglet());

    BoardIdentity::Set(0, '\0', SettingsManager::DeviceInfo::kSerialNumberInvalid);
}
