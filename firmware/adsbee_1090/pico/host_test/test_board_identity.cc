#include <cstring>

#include "board_identity.hh"
#include "gtest/gtest.h"
#include "settings.hh"
#include "spi_coprocessor.hh"
#include "spi_coprocessor_packet.hh"

static constexpr char kWingletPartCode[] = "010260008B-20251201-000042";

// The board info as the RP2040 writes it (SPICoprocessor::Write of a BoardInfo), received as the ESP32 does.
static SPICoprocessorPacket::SCWritePacket BoardInfoOnTheWire(const char* part_code) {
    ObjectDictionary::BoardInfo sent;
    strncpy(sent.part_code, part_code, sizeof(sent.part_code) - 1);
    SPICoprocessorPacket::SCWritePacket packet;
    packet.cmd = ObjectDictionary::SCCommand::kCmdWriteToSlaveRequireAck;
    packet.addr = ObjectDictionary::Address::kAddrBoardInfo;
    packet.offset = 0;
    packet.len = sizeof(sent);
    memcpy(packet.data, &sent, packet.len);
    packet.PopulateCRC();
    return SPICoprocessorPacket::SCWritePacket(packet.GetBuf(), packet.GetBufLenBytes());
}

static void ResetBoardIdentity() { BoardIdentity::Set(0, '\0', SettingsManager::DeviceInfo::kSerialNumberInvalid); }

TEST(BoardInfo, IsThePartCodeOnly) {
    EXPECT_EQ(sizeof(ObjectDictionary::BoardInfo), SettingsManager::DeviceInfo::kPartCodeLen + 1u);
    // One write, no multi-packet transfer.
    EXPECT_LT(sizeof(ObjectDictionary::BoardInfo), SPICoprocessorPacket::SCWritePacket::kDataMaxLenBytes);
}

TEST(BoardIdentity, FromBoardInfoWrite) {
    SPICoprocessorPacket::SCWritePacket received = BoardInfoOnTheWire(kWingletPartCode);
    ASSERT_TRUE(received.IsValid());
    ASSERT_TRUE(BoardIdentity::SetFromBoardInfo(received.data, received.len, received.offset));

    SettingsManager::DeviceInfo device_info;
    strncpy(device_info.part_code, kWingletPartCode, SettingsManager::DeviceInfo::kPartCodeLen);
    EXPECT_TRUE(BoardIdentity::IsKnown());
    EXPECT_TRUE(BoardIdentity::IsWinglet());
    EXPECT_EQ(BoardIdentity::PartNumber(), SettingsManager::DeviceInfo::kPNADSBeeWinglet);
    EXPECT_EQ(BoardIdentity::PartRev(), 'B');
    EXPECT_EQ(BoardIdentity::SerialNumber(), device_info.GetSerialNumber());
    EXPECT_STREQ(BoardIdentity::PartCode(), kWingletPartCode);
    EXPECT_STREQ(BoardIdentity::ProductName(), "ADSBee Winglet");
    ResetBoardIdentity();
}

TEST(BoardIdentity, UnprovisionedBoardStaysUnknown) {
    // An RP2040 without device info sends an empty part code: accepted (the ESP32 acks it), board unknown.
    SPICoprocessorPacket::SCWritePacket received = BoardInfoOnTheWire("");
    ASSERT_TRUE(BoardIdentity::SetFromBoardInfo(received.data, received.len, received.offset));
    EXPECT_FALSE(BoardIdentity::IsKnown());
    EXPECT_FALSE(BoardIdentity::IsWinglet());
    EXPECT_STREQ(BoardIdentity::ProductName(), "ADSBee");

    // Erased flash (0xFF) is no part code either.
    ObjectDictionary::BoardInfo erased;
    memset(erased.part_code, 0xFF, sizeof(erased.part_code));
    ASSERT_TRUE(BoardIdentity::SetFromBoardInfo((uint8_t*)&erased, sizeof(erased), 0));
    EXPECT_FALSE(BoardIdentity::IsKnown());
}

TEST(BoardIdentity, RejectsPartialBoardInfo) {
    SPICoprocessorPacket::SCWritePacket received = BoardInfoOnTheWire(kWingletPartCode);
    EXPECT_FALSE(BoardIdentity::SetFromBoardInfo(received.data, received.len - 1, 0));
    EXPECT_FALSE(BoardIdentity::SetFromBoardInfo(received.data, received.len, 1));
    EXPECT_FALSE(BoardIdentity::IsKnown());
}
