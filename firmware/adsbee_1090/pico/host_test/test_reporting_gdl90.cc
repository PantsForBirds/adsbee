#include "awb_test_utils.hh"
#include "fec.hh"
#include "gdl90_utils.hh"
#include "gtest/gtest.h"
#include "unit_conversions.hh"

GDL90Reporter gdl90;

TEST(GDL90Utils, TestWriteBufferWithEscapes) {
    uint8_t to_buf[GDL90Reporter::kGDL90MessageMaxLenBytes];

    // These examples are from page 5 of the GDL90 spec below:
    // https://www.faa.gov/sites/faa.gov/files/air_traffic/technology/adsb/archival/GDL90_Public_ICD_RevA.PDF

    // Start of message ID #2 with second byte 0x7E.
    // Omit actual start of message flag since that doesn't get passed to WriteBuffer.
    uint8_t from_buf_0[] = {0x02, 0x7E, 0x05};
    uint16_t from_buf_0_len_bytes = 3;
    ASSERT_EQ(4, gdl90.WriteBufferWithGDL90Escapes(to_buf, sizeof(to_buf), from_buf_0, from_buf_0_len_bytes));
    EXPECT_EQ(to_buf[0], 0x02);
    EXPECT_EQ(to_buf[1], 0x7D);
    EXPECT_EQ(to_buf[2], 0x5E);
    EXPECT_EQ(to_buf[3], 0x05);

    // Start of message ID #3 with second byte 0x7D.
    // Omit actual start of message flag since that doesn't get passed to WriteBuffer.
    uint8_t from_buf_1[] = {0x03, 0x7D, 0x06};
    uint16_t from_buf_1_len_bytes = 3;
    ASSERT_EQ(4, gdl90.WriteBufferWithGDL90Escapes(to_buf, sizeof(to_buf), from_buf_1, from_buf_1_len_bytes));
    EXPECT_EQ(to_buf[0], 0x03);
    EXPECT_EQ(to_buf[1], 0x7D);
    EXPECT_EQ(to_buf[2], 0x5D);
    EXPECT_EQ(to_buf[3], 0x06);

    // End of message with CRC value of 0x7D 0x7E.
    // Omit end of message flag since that doesn't get passed to the WriteBuffer function.
    uint8_t from_buf_2[] = {0x01, 0x09, 0x10, 0x7D, 0x7E};
    uint16_t from_buf_2_len_bytes = 5;
    ASSERT_EQ(7, gdl90.WriteBufferWithGDL90Escapes(to_buf, sizeof(to_buf), from_buf_2, from_buf_2_len_bytes));
    EXPECT_EQ(to_buf[0], 0x01);
    EXPECT_EQ(to_buf[1], 0x09);
    EXPECT_EQ(to_buf[2], 0x10);
    EXPECT_EQ(to_buf[3], 0x7D);
    EXPECT_EQ(to_buf[4], 0x5D);
    EXPECT_EQ(to_buf[5], 0x7D);
    EXPECT_EQ(to_buf[6], 0x5E);
}

void crc_init(uint16_t crc16_table[]) {
    unsigned int i, bitctr, crc;
    for (i = 0; i < 256; i++) {
        crc = (i << 8);
        for (bitctr = 0; bitctr < 8; bitctr++) {
            crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
        }
        crc16_table[i] = crc;
    }
}

TEST(GDL90Utils, PrintCRCTable) {
    uint16_t crc16_table[256];
    crc_init(crc16_table);
    printf("uint16_t crc16_table[256] = {");
    for (uint16_t i = 0; i < 256; i++) {
        printf("0x%x%s", crc16_table[i], i < 255 ? ", " : "};\r\n");
    }
}

TEST(GDL90Utils, CalcCRC16) {
    // 0x7E 0x00 0x81 0x41 0xDB 0xD0 0x08 0x02 0xB3 0x8B 0x7E
    uint8_t unescaped_message[] = {0x00, 0x81, 0x41, 0xDB, 0xD0, 0x08, 0x02};
    ASSERT_EQ(0x8BB3, gdl90.CalculateGDL90CRC16(unescaped_message, 7));

    uint8_t crc_unescaped[] = {0xB3, 0x8B};  // LSB first.
    uint8_t crc_escaped[4];
    ASSERT_EQ(2, gdl90.WriteBufferWithGDL90Escapes(crc_escaped, sizeof(crc_escaped), crc_unescaped, 2));
    EXPECT_EQ(crc_escaped[0], 0xB3);
    EXPECT_EQ(crc_escaped[1], 0x8B);
}

TEST(GDL90Utils, WriteGDL90Message) {
    // 0x7E 0x00 0x81 0x41 0xDB 0xD0 0x08 0x02 0xB3 0x8B 0x7E
    uint8_t buf[GDL90Reporter::kGDL90MessageMaxLenBytes];
    memset(buf, 0xFF, GDL90Reporter::kGDL90MessageMaxLenBytes);  // For easier debugging.
    uint8_t unescaped_message[] = {0x00, 0x81, 0x41, 0xDB, 0xD0, 0x08, 0x02};
    ASSERT_EQ(11, gdl90.WriteGDL90Message(buf, GDL90Reporter::kGDL90MessageMaxLenBytes, unescaped_message,
                                          sizeof(unescaped_message)));
    EXPECT_EQ(buf[0], 0x7E);
    EXPECT_EQ(buf[1], 0x00);
    EXPECT_EQ(buf[2], 0x81);
    EXPECT_EQ(buf[3], 0x41);
    EXPECT_EQ(buf[4], 0xDB);
    EXPECT_EQ(buf[5], 0xD0);
    EXPECT_EQ(buf[6], 0x08);
    EXPECT_EQ(buf[7], 0x02);
    EXPECT_EQ(buf[8], 0xB3);
    EXPECT_EQ(buf[9], 0x8B);
    EXPECT_EQ(buf[10], 0x7E);
}

TEST(GDL90Utils, HeartBeatMessage) {
    // 0x7E 0x00 0x81 0x41 0xDB 0xD0 0x08 0x02 0xB3 0x8B 0x7E
    uint8_t buf[GDL90Reporter::kGDL90MessageMaxLenBytes];
    // Set Status Byte 1 = 0b10000001.
    gdl90.gnss_position_valid = true;
    gdl90.maintenance_required = false;
    gdl90.csa_requested = true;
    gdl90.csa_not_available = false;
    // Set Status Byte 2 = 0b01000001.
    gdl90.utc_timing_is_valid = true;
    // Timestamp must have MS bit = 0b0.
    uint32_t timestamp = (0b0 << 16) | 0xD0DB;  // Set timestamp to match sample message.
    uint16_t mode_s_message_counts = 2;
    uint16_t uat_message_counts = 1;
    ASSERT_EQ(11, gdl90.WriteGDL90HeartbeatMessage(buf, GDL90Reporter::kGDL90MessageMaxLenBytes, timestamp,
                                                   mode_s_message_counts, uat_message_counts));
    EXPECT_EQ(buf[0], 0x7E);
    EXPECT_EQ(buf[1], 0x00);
    EXPECT_EQ(buf[2], 0x81);
    EXPECT_EQ(buf[3], 0x41);
    EXPECT_EQ(buf[4], 0xDB);
    EXPECT_EQ(buf[5], 0xD0);
    EXPECT_EQ(buf[6], 0x08);
    EXPECT_EQ(buf[7], 0x02);
    EXPECT_EQ(buf[8], 0xB3);
    EXPECT_EQ(buf[9], 0x8B);
    EXPECT_EQ(buf[10], 0x7E);

    // UAT count clamped to 5 bits (max 31). Spec §3.1.4: bits 7..3 of byte 6.
    gdl90.WriteGDL90HeartbeatMessage(buf, GDL90Reporter::kGDL90MessageMaxLenBytes, timestamp, 0, 31);
    EXPECT_EQ(buf[6] & 0xF8, 31 << 3);  // All 5 UAT bits set.
    gdl90.WriteGDL90HeartbeatMessage(buf, GDL90Reporter::kGDL90MessageMaxLenBytes, timestamp, 0, 32);
    EXPECT_EQ(buf[6] & 0xF8, 31 << 3);  // 32 should clamp to 31.
    gdl90.WriteGDL90HeartbeatMessage(buf, GDL90Reporter::kGDL90MessageMaxLenBytes, timestamp, 0, 256);
    EXPECT_EQ(buf[6] & 0xF8, 31 << 3);  // 256 would wrap to 0 if narrowed before clamping; must clamp to 31.

    // Mode S count clamped to 10 bits (max 1023). Spec §3.1.4: bits 1..0 of byte 6 (MS) + byte 7 (LS).
    gdl90.WriteGDL90HeartbeatMessage(buf, GDL90Reporter::kGDL90MessageMaxLenBytes, timestamp, 1023, 0);
    EXPECT_EQ(buf[6] & 0x03, 0x03);  // MS 2 bits = 0b11.
    EXPECT_EQ(buf[7], 0xFF);         // LS 8 bits = 0xFF.
    gdl90.WriteGDL90HeartbeatMessage(buf, GDL90Reporter::kGDL90MessageMaxLenBytes, timestamp, 1024, 0);
    EXPECT_EQ(buf[6] & 0x03, 0x03);  // 1024 clamps to 1023.
    EXPECT_EQ(buf[7], 0xFF);
}

TEST(GDL90Utils, InitMessage) {
    // TODO: Add tests here!
}

/**
 * Compare two buffers, removing GDL90 escape characters from the first buffer as they are encountered.
 * @param[in] unescaped_buffer Buffer containing unescaped data to compare against.
 * @param[in] unescaped_buffer_length Length of the unescaped buffer to compare, in bytes.
 * @param[in] escaped_buffer Buffer containing GDL90-escaped data.
 * @retval The number of characters parsed in the escape buffer corresponding to the unescaped buffer length that was
 * scanned.
 */
uint16_t CheckBuffersEqualInjectEscapes(uint8_t* unescaped_buffer, uint16_t unescaped_buffer_length,
                                        uint8_t* escaped_buffer) {
    uint16_t escaped_index = 0;
    for (uint16_t i = 0; i < unescaped_buffer_length; i++) {
        if (unescaped_buffer[i] == GDL90Reporter::kGDL90ControlEscapeChar ||
            unescaped_buffer[i] == GDL90Reporter::kGDL90ControlEscapeChar) {
            EXPECT_EQ(escaped_buffer[escaped_index], GDL90Reporter::kGDL90ControlEscapeChar)
                << "Escape char mismatch at escaped_index=" << escaped_index << " unescaped_index=" << i;
            escaped_index++;
            EXPECT_EQ(escaped_buffer[escaped_index], unescaped_buffer[i] ^ 0x20)
                << "Escaped value mismatch at escaped_index=" << escaped_index << " unescaped_index=" << i;
            escaped_index++;
        } else {
            EXPECT_EQ(escaped_buffer[escaped_index], unescaped_buffer[i])
                << "Value mismatch at escaped_index=" << escaped_index << " unescaped_index=" << i;
            escaped_index++;
        }
    }
    return escaped_index;
}

TEST(GDL90Utils, UplinkDataMessage) {
    // TODO: Add tests here!
    const char* frame_data_hex =
        "3514c952d65ca7b0158000210de09082102d30cb00082f0d1e012d30cb000000000000000fd900011710120118173ba9c9635e4c001580"
        "00210e9e0082102cf04b00082f521e012cf04b000000000000000fd900011a0f00011f0001a916435a6800278000350e1d682210000000"
        "ff004491387c4d5060cb4c74d35833d75db9c337f2d38df87d07d27f3cb0ca030f5dfc75c31cb4c74d357f1d70c72d70c73c1fc30c1fc7"
        "8c1f05f65f7f3cb0c8c3d77df780288000350e1d682210000000ff004691347c4d5060cb4c74d35833d75db9c317f2d70db37d07d27f3c"
        "b0ca02091c87f1d70c72d31d34d5fc75c31cb5c31cf07f1e307f2e707c17d97dfcf2c322091c87df78002d00067408605c93844e008316"
        "0cb5c30c306a080651c5f1cb0c30707c78c30c1c0f2d30c30703cf0c30c1c133d30c30820cf9c30c1c65e718cf5cb2af0c20cf6cf1b71c"
        "e0c31d31b72de0c33d70d36830d36db5da0cf6d72d7879d000000000000000000000000000000000000000000000000000000000000000"
        "0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000";  // frame_data_hex
    uint16_t frame_length_bytes = 432;  // frame_length_bytes

    // Create encoded data frame.
    uint8_t decoded_data_frame[RawUATUplinkPacket::kUplinkMessagePayloadNumBytes] = {0};
    HexStringToByteBuffer(decoded_data_frame, frame_data_hex, frame_length_bytes);
    uint8_t encoded_data_frame[RawUATUplinkPacket::kUplinkMessageNumBytes] = {0};
    uat_rs.EncodeUplinkMessage(encoded_data_frame, decoded_data_frame);
    PrintByteBuffer("Decoded uplink payload:", decoded_data_frame, DecodedUATUplinkPacket::kDecodedPayloadNumBytes);
    PrintByteBuffer("Encoded uplink message:", encoded_data_frame, RawUATUplinkPacket::kUplinkMessageNumBytes);
    int16_t sigs_dbm = -10;                                 // Dummy signal strength.
    int16_t sigq_bits = 0;                                  // Dummy signal quality.
    uint64_t mlat_48mhz_64bit_counts = 0x1234567812345678;  // Dummy timestamp.
    DecodedUATUplinkPacket packet(RawUATUplinkPacket(encoded_data_frame, RawUATUplinkPacket::kUplinkMessageNumBytes,
                                                     sigs_dbm, sigq_bits, mlat_48mhz_64bit_counts));

    uint8_t gdl90_uplink_message[600];
    memset(gdl90_uplink_message, 0xFF, sizeof(gdl90_uplink_message));
    // First try writing to a buffer that's too small.
    uint16_t gdl90_uplink_message_len_bytes = gdl90.WriteGDL90UplinkDataMessage(
        gdl90_uplink_message, 10, packet.decoded_payload, DecodedUATUplinkPacket::kDecodedPayloadNumBytes);
    EXPECT_LE(gdl90_uplink_message_len_bytes, 10);  // Abbreviated write for buffer that is too short.
    for (uint16_t i = 10; i < sizeof(gdl90_uplink_message); i++) {
        EXPECT_EQ(0xFF, gdl90_uplink_message[i]);  // Ensure no writes past buffer end.
    }

    // Now try with a sufficiently large buffer.
    gdl90_uplink_message_len_bytes =
        gdl90.WriteGDL90UplinkDataMessage(gdl90_uplink_message, sizeof(gdl90_uplink_message), packet.decoded_payload,
                                          DecodedUATUplinkPacket::kDecodedPayloadNumBytes,
                                          GDL90Reporter::MLAT48MHz64BitCountsToUATTORTicks(mlat_48mhz_64bit_counts));
    EXPECT_GT(gdl90_uplink_message_len_bytes,
              DecodedUATUplinkPacket::kDecodedPayloadNumBytes);  // Should be larger than payload due to message ID and
                                                                 // escaping.
    // Check flag byte.
    EXPECT_EQ(0x7E, gdl90_uplink_message[0]);
    // Check message ID.
    EXPECT_EQ(GDL90Reporter::kGDL90MessageIDUplinkData, gdl90_uplink_message[1]);
    uint16_t gdl90_msg_index = 2;  // Start after flag byte and message ID.
    // Check 3-byte TOR.
    uint32_t tor = GDL90Reporter::MLAT48MHz64BitCountsToUATTORTicks(
        mlat_48mhz_64bit_counts);  // Should match the value passed in above.
    uint8_t tor_bytes[3] = {static_cast<uint8_t>(tor & 0xFF), static_cast<uint8_t>((tor >> 8) & 0xFF),
                            static_cast<uint8_t>((tor >> 16) & 0xFF)};
    gdl90_msg_index += CheckBuffersEqualInjectEscapes(tor_bytes, 3, &gdl90_uplink_message[gdl90_msg_index]);
    // Check message contents byte by byte including escapes after every 0x7E.
    gdl90_msg_index +=
        CheckBuffersEqualInjectEscapes(packet.decoded_payload, DecodedUATUplinkPacket::kDecodedPayloadNumBytes,
                                       &gdl90_uplink_message[gdl90_msg_index]);
    // CRC is calculated on the unescaped header and payload, excluding the initial flag byte.
    uint8_t unescaped_message_for_crc[1 + 3 + DecodedUATUplinkPacket::kDecodedPayloadNumBytes];
    uint16_t unescaped_len = 0;
    unescaped_message_for_crc[unescaped_len++] = GDL90Reporter::kGDL90MessageIDUplinkData;
    unescaped_message_for_crc[unescaped_len++] = tor_bytes[0];
    unescaped_message_for_crc[unescaped_len++] = tor_bytes[1];
    unescaped_message_for_crc[unescaped_len++] = tor_bytes[2];
    memcpy(&unescaped_message_for_crc[unescaped_len], packet.decoded_payload,
           DecodedUATUplinkPacket::kDecodedPayloadNumBytes);
    unescaped_len += DecodedUATUplinkPacket::kDecodedPayloadNumBytes;
    uint16_t expected_crc = gdl90.CalculateGDL90CRC16(unescaped_message_for_crc, unescaped_len);
    // Check CRC bytes including escapes.
    uint8_t crc_bytes[2] = {static_cast<uint8_t>(expected_crc & 0xFF), static_cast<uint8_t>(expected_crc >> 8)};
    gdl90_msg_index += CheckBuffersEqualInjectEscapes(crc_bytes, 2, &gdl90_uplink_message[gdl90_msg_index]);
    // Check ending flag byte.
    EXPECT_EQ(0x7E, gdl90_uplink_message[gdl90_msg_index++]);
}

TEST(GDL90Utils, WriteGDL90MessageBufferOverrunProtection) {
    // Test that WriteGDL90Message properly respects buffer boundaries and doesn't overrun.

    // Create a simple message (Message ID 0x00 with 2 bytes of data)
    uint8_t unescaped_message[] = {0x00, 0x01, 0x02};
    uint8_t unescaped_message_len = sizeof(unescaped_message);

    // Expected minimum size for this message without escapes:
    // 1 (start flag) + 3 (message) + 2 (CRC) + 1 (end flag) = 7 bytes

    // Test 1: Buffer size of 0 - should write nothing
    {
        uint8_t buf[10];
        memset(buf, 0xAA, sizeof(buf));  // Fill with pattern to detect writes
        uint16_t written = gdl90.WriteGDL90Message(buf, 0, unescaped_message, unescaped_message_len);
        EXPECT_EQ(0, written);
        // Verify no bytes were written
        for (size_t i = 0; i < sizeof(buf); i++) {
            EXPECT_EQ(0xAA, buf[i]) << "Buffer modified at index " << i;
        }
    }

    // Test 2: Buffer size of 1 - should only write start flag, then stop
    {
        uint8_t buf[10];
        memset(buf, 0xAA, sizeof(buf));
        uint16_t written = gdl90.WriteGDL90Message(buf, 1, unescaped_message, unescaped_message_len);
        EXPECT_LE(written, 1);
        // Verify no writes past buffer end
        for (size_t i = 1; i < sizeof(buf); i++) {
            EXPECT_EQ(0xAA, buf[i]) << "Buffer overrun at index " << i;
        }
    }

    // Test 3: Buffer size exactly for start flag + message (no CRC, no end flag)
    {
        uint8_t buf[10];
        memset(buf, 0xAA, sizeof(buf));
        uint16_t written = gdl90.WriteGDL90Message(buf, 4, unescaped_message, unescaped_message_len);
        EXPECT_LE(written, 4);
        // Verify no writes past buffer end
        for (size_t i = 4; i < sizeof(buf); i++) {
            EXPECT_EQ(0xAA, buf[i]) << "Buffer overrun at index " << i;
        }
    }

    // Test 4: Buffer size almost enough (missing 1 byte for end flag)
    {
        uint8_t buf[10];
        memset(buf, 0xAA, sizeof(buf));
        uint16_t written = gdl90.WriteGDL90Message(buf, 6, unescaped_message, unescaped_message_len);
        EXPECT_LE(written, 6);
        // Verify no writes past buffer end
        for (size_t i = 6; i < sizeof(buf); i++) {
            EXPECT_EQ(0xAA, buf[i]) << "Buffer overrun at index " << i;
        }
    }

    // Test 5: Buffer with exact size needed (should succeed)
    {
        uint8_t buf[20];
        memset(buf, 0xAA, sizeof(buf));
        uint16_t written = gdl90.WriteGDL90Message(buf, 7, unescaped_message, unescaped_message_len);
        EXPECT_EQ(7, written);
        EXPECT_EQ(0x7E, buf[0]);  // Start flag
        EXPECT_EQ(0x7E, buf[6]);  // End flag
        // Verify no writes past buffer end
        for (size_t i = 7; i < sizeof(buf); i++) {
            EXPECT_EQ(0xAA, buf[i]) << "Buffer overrun at index " << i;
        }
    }

    // Test 6: Message with escape characters requiring more space
    {
        // Message containing 0x7E (flag byte) which requires escaping
        uint8_t escape_message[] = {0x00, 0x7E, 0x02};
        uint8_t buf[20];
        memset(buf, 0xAA, sizeof(buf));

        // With escaping, the 0x7E becomes 0x7D 0x5E, so message grows by 1 byte
        // Expected: 1 (start) + 1 (0x00) + 2 (escaped 0x7E) + 1 (0x02) + 2 (CRC) + 1 (end) = 8 bytes minimum
        // But CRC might also need escaping, so could be more

        // Try with insufficient buffer (7 bytes - would fit unescaped but not escaped)
        uint16_t written = gdl90.WriteGDL90Message(buf, 7, escape_message, sizeof(escape_message));
        EXPECT_LE(written, 7);
        // Verify no writes past buffer end
        for (size_t i = 7; i < sizeof(buf); i++) {
            EXPECT_EQ(0xAA, buf[i]) << "Buffer overrun at index " << i;
        }
    }

    // Test 7: Multiple escape characters
    {
        // Message with multiple bytes requiring escapes
        uint8_t multi_escape[] = {0x00, 0x7E, 0x7D, 0x7E};
        uint8_t buf[20];
        memset(buf, 0xAA, sizeof(buf));

        // Try with various buffer sizes
        for (uint16_t buf_size = 0; buf_size < 15; buf_size++) {
            memset(buf, 0xAA, sizeof(buf));
            uint16_t written = gdl90.WriteGDL90Message(buf, buf_size, multi_escape, sizeof(multi_escape));
            EXPECT_LE(written, buf_size) << "Overwrote buffer with size " << buf_size;
            // Verify no writes past buffer end
            for (size_t i = buf_size; i < sizeof(buf); i++) {
                EXPECT_EQ(0xAA, buf[i]) << "Buffer overrun at index " << i << " with buffer size " << buf_size;
            }
        }
    }

    // Test 8: Large message with small buffer
    {
        uint8_t large_message[100];
        for (size_t i = 0; i < sizeof(large_message); i++) {
            large_message[i] = i & 0xFF;
        }

        uint8_t buf[20];
        memset(buf, 0xAA, sizeof(buf));
        uint16_t written = gdl90.WriteGDL90Message(buf, 10, large_message, sizeof(large_message));
        EXPECT_LE(written, 10);
        // Verify no writes past buffer end
        for (size_t i = 10; i < sizeof(buf); i++) {
            EXPECT_EQ(0xAA, buf[i]) << "Buffer overrun at index " << i;
        }
    }
}

// Decodes a 24-bit signed binary fraction (resolution 180/2^23 deg) from three big-endian message bytes.
static float DecodeLatLon24(const uint8_t* bytes) {
    int32_t raw = (bytes[0] << 16) | (bytes[1] << 8) | bytes[2];
    if (raw & 0x800000) raw -= 0x1000000;  // Sign extend.
    return raw * (180.0f / 8388608.0f);
}

TEST(GDL90Utils, OwnshipReportFromGNSS) {
    SettingsManager::RxPosition rx_position;
    rx_position.source = SettingsManager::RxPosition::kPositionSourceGNSS;
    rx_position.latitude_awb = DegToAWB(37.5f);
    rx_position.longitude_awb = DegToAWB(-122.0f);
    rx_position.gnss_altitude_ft = 1500;
    rx_position.baro_altitude_ft = 1234;  // Stale: must NOT leak into a GNSS ownship report.
    rx_position.heading_deg = 90.0f;
    rx_position.speed_kts = 45;
    rx_position.icao_address = 0xABCDEF;  // Irrelevant for GNSS: ownship must be self-assigned.

    GDL90Reporter::GDL90TargetReportData data;
    ASSERT_TRUE(GDL90Reporter::BuildOwnshipReportData(data, rx_position, /*rx_position_available=*/true));
    EXPECT_EQ(data.address_type, GDL90Reporter::GDL90TargetReportData::kAddressTypeADSBWithSelfAssignedAddress);
    EXPECT_EQ(data.participant_address, 0u);
    EXPECT_FLOAT_EQ(AWBToDeg(data.latitude_awb), 37.5f);
    EXPECT_FLOAT_EQ(AWBToDeg(data.longitude_awb), -122.0f);
    EXPECT_EQ(data.altitude_ft, INT32_MIN);  // Pressure altitude unknown from GNSS: invalid, never GNSS altitude.
    EXPECT_FLOAT_EQ(data.speed_kts, 45.0f);
    EXPECT_FLOAT_EQ(data.direction_deg, 90.0f);
    EXPECT_EQ(data.navigation_integrity_category, 8);
    EXPECT_EQ(data.navigation_accuracy_category_position, 8);
    EXPECT_EQ(data.misc_indicators, 0b1001);  // Airborne (45 kt > 30 kt), true track angle.
    EXPECT_STREQ(data.callsign, "ADSBEE  ");

    // Encode it and check the wire format. None of the payload bytes below need escaping.
    uint8_t buf[GDL90Reporter::kGDL90MessageMaxLenBytes];
    uint16_t len = gdl90.WriteGDL90TargetReportMessage(buf, sizeof(buf), data, /*ownship=*/true);
    ASSERT_EQ(len, 32);  // 1 flag + 28 payload + 2 CRC + 1 flag.
    EXPECT_EQ(buf[0], 0x7E);
    EXPECT_EQ(buf[1], GDL90Reporter::kGDL90MessageIDOwnshipReport);
    EXPECT_EQ(buf[2], 0x01);  // No traffic alert, self-assigned address type.
    EXPECT_EQ(buf[3], 0x00);  // Participant address 0x000000.
    EXPECT_EQ(buf[4], 0x00);
    EXPECT_EQ(buf[5], 0x00);
    EXPECT_NEAR(DecodeLatLon24(buf + 6), 37.5f, 1e-4f);
    EXPECT_NEAR(DecodeLatLon24(buf + 9), -122.0f, 1e-4f);
    EXPECT_EQ(buf[12], 0xFF);  // Altitude 0xFFF = invalid.
    EXPECT_EQ(buf[13], 0xF9);  // Altitude LS nibble + misc indicators 0b1001.
    EXPECT_EQ(buf[14], 0x88);  // NIC 8, NACp 8.
    EXPECT_EQ(buf[15], 0x02);  // Horizontal velocity 45 kt = 0x02D.
    EXPECT_EQ(buf[16] & 0xF0, 0xD0);
    EXPECT_EQ(buf[18], 64);  // 90 deg * 256/360.
    EXPECT_EQ(memcmp(buf + 20, "ADSBEE  ", 8), 0);
    EXPECT_EQ(buf[31], 0x7E);
}

TEST(GDL90Utils, OwnshipReportFromTrackedAircraft) {
    SettingsManager::RxPosition rx_position;
    rx_position.source = SettingsManager::RxPosition::kPositionSourceAircraftMatchingICAO;
    rx_position.latitude_awb = DegToAWB(40.0f);
    rx_position.longitude_awb = DegToAWB(-75.0f);
    rx_position.gnss_altitude_ft = 3100;
    rx_position.baro_altitude_ft = 3000;
    rx_position.heading_deg = 180.0f;
    rx_position.speed_kts = 5;
    rx_position.icao_address = 0xABCDEF;

    GDL90Reporter::GDL90TargetReportData data;
    ASSERT_TRUE(GDL90Reporter::BuildOwnshipReportData(data, rx_position, /*rx_position_available=*/true));
    EXPECT_EQ(data.participant_address, 0xABCDEFu);  // Bootstrapping off a real aircraft: carry its ICAO.
    EXPECT_EQ(data.altitude_ft, 3000);              // Aircraft supplies a pressure altitude.
    EXPECT_EQ(data.misc_indicators, 0b0001);        // On the ground (5 kt), true track angle.
}

TEST(GDL90Utils, OwnshipReportWithoutPosition) {
    SettingsManager::RxPosition rx_position;
    rx_position.latitude_awb = DegToAWB(37.5f);
    rx_position.longitude_awb = DegToAWB(-122.0f);
    rx_position.speed_kts = 100;
    rx_position.icao_address = 0xABCDEF;

    // A GNSS source with no fresh fix must not send its last coordinates.
    rx_position.source = SettingsManager::RxPosition::kPositionSourceGNSS;
    GDL90Reporter::GDL90TargetReportData data;
    data.latitude_awb = DegToAWB(1.0f);  // Prove the builder resets stale contents.
    EXPECT_FALSE(GDL90Reporter::BuildOwnshipReportData(data, rx_position, /*rx_position_available=*/false));
    EXPECT_FLOAT_EQ(AWBToDeg(data.latitude_awb), 0.0f);
    EXPECT_FLOAT_EQ(AWBToDeg(data.longitude_awb), 0.0f);
    EXPECT_EQ(data.navigation_integrity_category, 0);  // GDL90 "no position" convention: lat, lon, NIC all zero.
    EXPECT_EQ(data.participant_address, 0u);
    EXPECT_EQ(data.address_type, GDL90Reporter::GDL90TargetReportData::kAddressTypeADSBWithSelfAssignedAddress);
    EXPECT_STREQ(data.callsign, "ADSBEE  ");

    // Receiver locations that are not this device's own movement are never ownship, even when available.
    for (auto source : {SettingsManager::RxPosition::kPositionSourceNone, SettingsManager::RxPosition::kPositionSourceFixed,
                        SettingsManager::RxPosition::kPositionSourceLowestAircraft}) {
        rx_position.source = source;
        EXPECT_FALSE(GDL90Reporter::IsValidOwnshipSource(source));
        EXPECT_FALSE(GDL90Reporter::BuildOwnshipReportData(data, rx_position, /*rx_position_available=*/true))
            << "source " << static_cast<int>(source);
        EXPECT_FLOAT_EQ(AWBToDeg(data.latitude_awb), 0.0f);
        EXPECT_EQ(data.navigation_integrity_category, 0);
    }
    EXPECT_TRUE(GDL90Reporter::IsValidOwnshipSource(SettingsManager::RxPosition::kPositionSourceGNSS));
    EXPECT_TRUE(GDL90Reporter::IsValidOwnshipSource(SettingsManager::RxPosition::kPositionSourceAircraftMatchingICAO));
}

// Encodes an Ownship Geometric Altitude message and returns the unescaped altitude and vertical metrics words.
static void WriteGeoAltitude(int32_t geo_altitude_ft, bool vertical_warning, uint16_t vfom_m, uint16_t& altitude_word,
                             uint16_t& vertical_metrics_word) {
    GDL90Reporter::GDL90OwnshipGeometricAltitudeData data;
    data.geo_altitude_ft = geo_altitude_ft;
    data.vertical_warning = vertical_warning;
    data.vfom_m = vfom_m;
    uint8_t buf[GDL90Reporter::kGDL90MessageMaxLenBytes];
    uint16_t len = gdl90.WriteGDL90OwnshipGeometricAltitudeMessage(buf, sizeof(buf), data);
    // Undo the escapes so the payload bytes can be read by position.
    uint8_t unescaped[16];
    uint16_t num_unescaped = 0;
    for (uint16_t i = 1; i + 1 < len; i++) {
        unescaped[num_unescaped++] = buf[i] == 0x7D ? buf[++i] ^ 0x20 : buf[i];
    }
    ASSERT_EQ(buf[0], 0x7E);
    ASSERT_EQ(buf[len - 1], 0x7E);
    ASSERT_EQ(num_unescaped, 7);  // ID + 4 payload + 2 CRC.
    EXPECT_EQ(unescaped[0], GDL90Reporter::kGDL90MessageIDOwnshipGeometricAltitude);
    EXPECT_EQ(gdl90.CalculateGDL90CRC16(unescaped, 5), unescaped[5] | (unescaped[6] << 8));
    altitude_word = (unescaped[1] << 8) | unescaped[2];
    vertical_metrics_word = (unescaped[3] << 8) | unescaped[4];
}

TEST(GDL90Utils, OwnshipGeometricAltitudeEncoding) {
    const uint16_t kNA = GDL90Reporter::GDL90OwnshipGeometricAltitudeData::kVFOMNotAvailable;
    uint16_t alt, vm;
    // ICD 3.8 examples: 5 ft resolution, signed.
    WriteGeoAltitude(1000, false, kNA, alt, vm);
    EXPECT_EQ(alt, 0x00C8);
    EXPECT_EQ(vm, 0x7FFF);  // VFOM not available, no warning.
    WriteGeoAltitude(-1000, false, kNA, alt, vm);
    EXPECT_EQ(alt, 0xFF38);
    WriteGeoAltitude(0, false, kNA, alt, vm);
    EXPECT_EQ(alt, 0x0000);

    // Rounded to the nearest 5 ft step, halves away from zero.
    WriteGeoAltitude(1002, false, kNA, alt, vm);
    EXPECT_EQ(alt, 200);
    WriteGeoAltitude(1003, false, kNA, alt, vm);
    EXPECT_EQ(alt, 201);
    WriteGeoAltitude(-1002, false, kNA, alt, vm);
    EXPECT_EQ(alt, static_cast<uint16_t>(-200));
    WriteGeoAltitude(-1003, false, kNA, alt, vm);
    EXPECT_EQ(alt, static_cast<uint16_t>(-201));

    // Clamped to the 16-bit field (+163,835 ft / -163,840 ft).
    WriteGeoAltitude(163835, false, kNA, alt, vm);
    EXPECT_EQ(alt, 0x7FFF);
    WriteGeoAltitude(500000, false, kNA, alt, vm);
    EXPECT_EQ(alt, 0x7FFF);
    WriteGeoAltitude(-500000, false, kNA, alt, vm);
    EXPECT_EQ(alt, 0x8000);

    // Vertical metrics, ICD 3.8 examples.
    WriteGeoAltitude(1000, false, 10, alt, vm);
    EXPECT_EQ(vm, 0x000A);
    WriteGeoAltitude(1000, true, 50, alt, vm);
    EXPECT_EQ(vm, 0x8032);
    WriteGeoAltitude(1000, true, kNA, alt, vm);
    EXPECT_EQ(vm, 0xFFFF);
    WriteGeoAltitude(1000, false, GDL90Reporter::GDL90OwnshipGeometricAltitudeData::kVFOMMaxMeters, alt, vm);
    EXPECT_EQ(vm, 0x7FFE);
}

TEST(GDL90Utils, OwnshipGeometricAltitudeFraming) {
    // 3190 ft = 638 = 0x027E: the 0x7E altitude byte must be escaped.
    GDL90Reporter::GDL90OwnshipGeometricAltitudeData data;
    data.geo_altitude_ft = 3190;
    data.vfom_m = 10;
    uint8_t buf[GDL90Reporter::kGDL90MessageMaxLenBytes];
    uint16_t len = gdl90.WriteGDL90OwnshipGeometricAltitudeMessage(buf, sizeof(buf), data);
    uint8_t unescaped[] = {0x0B, 0x02, 0x7E, 0x00, 0x0A};
    uint16_t crc = gdl90.CalculateGDL90CRC16(unescaped, sizeof(unescaped));
    uint8_t expected[16] = {0x7E, 0x0B, 0x02, 0x7D, 0x5E, 0x00, 0x0A};
    uint16_t n = 7;
    for (uint8_t b : {static_cast<uint8_t>(crc & 0xFF), static_cast<uint8_t>(crc >> 8)}) {
        if (b == 0x7E || b == 0x7D) {
            expected[n++] = 0x7D;
            expected[n++] = b ^ 0x20;
        } else {
            expected[n++] = b;
        }
    }
    expected[n++] = 0x7E;
    ASSERT_EQ(len, n);
    EXPECT_EQ(memcmp(buf, expected, n), 0);
}

TEST(GDL90Utils, VFOMFromAltitudeStdDev) {
    const uint16_t kNA = GDL90Reporter::GDL90OwnshipGeometricAltitudeData::kVFOMNotAvailable;
    EXPECT_EQ(GDL90Reporter::VFOMFromAltitudeStdDevCm(500), 10);  // 1.96 * 5 m = 9.8 m, rounded up.
    EXPECT_EQ(GDL90Reporter::VFOMFromAltitudeStdDevCm(0), 0);
    EXPECT_EQ(GDL90Reporter::VFOMFromAltitudeStdDevCm(1), 1);    // 0.0196 m rounds up to 1 m.
    EXPECT_EQ(GDL90Reporter::VFOMFromAltitudeStdDevCm(100), 2);  // 1.96 m.
    EXPECT_EQ(GDL90Reporter::VFOMFromAltitudeStdDevCm(5000), 98);  // Exactly 98 m: not rounded up.
    EXPECT_EQ(GDL90Reporter::VFOMFromAltitudeStdDevCm(5001), 99);
    EXPECT_EQ(GDL90Reporter::VFOMFromAltitudeStdDevCm(1671000), 32752);
    EXPECT_EQ(GDL90Reporter::VFOMFromAltitudeStdDevCm(1671735), 0x7FFE);  // 32766.006 m.
    EXPECT_EQ(GDL90Reporter::VFOMFromAltitudeStdDevCm(2000000), 0x7FFE);  // More than 32766 m.
    EXPECT_EQ(GDL90Reporter::VFOMFromAltitudeStdDevCm(INT32_MAX), 0x7FFE);
    EXPECT_EQ(GDL90Reporter::VFOMFromAltitudeStdDevCm(-1), kNA);
}

// A GNSS fix with a geoid separation and, optionally, an altitude error.
static GNSSFix FixWithGeoid(bool geoid_valid, int32_t geoid_cm, bool std_dev_valid = false, int32_t std_dev_cm = 0) {
    GNSSFix fix;
    fix.geoid_separation_valid = geoid_valid;
    fix.geoid_separation_cm = geoid_cm;
    fix.altitude_std_dev_valid = std_dev_valid;
    fix.altitude_std_dev_cm = std_dev_cm;
    return fix;
}

TEST(GDL90Utils, OwnshipGeometricAltitudeFromGNSS) {
    SettingsManager::RxPosition rx_position;
    rx_position.source = SettingsManager::RxPosition::kPositionSourceGNSS;
    rx_position.gnss_altitude_ft = 1500;  // MSL.
    rx_position.baro_altitude_ft = 1234;

    // HAE = MSL + geoid separation: -32.5 m = -106.6 ft -> 1393 ft. VFOM = 1.96 x 5 m, rounded up.
    GDL90Reporter::GDL90OwnshipGeometricAltitudeData data;
    ASSERT_TRUE(GDL90Reporter::BuildOwnshipGeometricAltitudeData(data, rx_position, /*rx_position_available=*/true,
                                                                 FixWithGeoid(true, -3250, true, 500)));
    EXPECT_EQ(data.geo_altitude_ft, 1393);
    EXPECT_EQ(data.vfom_m, 10);
    EXPECT_FALSE(data.vertical_warning);

    ASSERT_TRUE(GDL90Reporter::BuildOwnshipGeometricAltitudeData(data, rx_position, true, FixWithGeoid(true, 4690)));
    EXPECT_EQ(data.geo_altitude_ft, 1654);  // 1500 + 153.9.
    EXPECT_EQ(data.vfom_m, GDL90Reporter::GDL90OwnshipGeometricAltitudeData::kVFOMNotAvailable);

    // No geoid separation: an MSL value would be misread as HAE, so nothing is sent.
    EXPECT_FALSE(GDL90Reporter::BuildOwnshipGeometricAltitudeData(data, rx_position, true, FixWithGeoid(false, 0)));
    // No fresh fix.
    EXPECT_FALSE(
        GDL90Reporter::BuildOwnshipGeometricAltitudeData(data, rx_position, false, FixWithGeoid(true, -3250)));

    // Geoid separation rounds to the nearest foot: 15 cm = 0.49 ft, 16 cm = 0.52 ft.
    ASSERT_TRUE(GDL90Reporter::BuildOwnshipGeometricAltitudeData(data, rx_position, true, FixWithGeoid(true, 15)));
    EXPECT_EQ(data.geo_altitude_ft, 1500);
    ASSERT_TRUE(GDL90Reporter::BuildOwnshipGeometricAltitudeData(data, rx_position, true, FixWithGeoid(true, 16)));
    EXPECT_EQ(data.geo_altitude_ft, 1501);
    ASSERT_TRUE(GDL90Reporter::BuildOwnshipGeometricAltitudeData(data, rx_position, true, FixWithGeoid(true, -16)));
    EXPECT_EQ(data.geo_altitude_ft, 1499);
    // A geoid separation beyond 1 km is a bad sentence.
    EXPECT_FALSE(
        GDL90Reporter::BuildOwnshipGeometricAltitudeData(data, rx_position, true, FixWithGeoid(true, 100001)));
    EXPECT_FALSE(
        GDL90Reporter::BuildOwnshipGeometricAltitudeData(data, rx_position, true, FixWithGeoid(true, -100001)));
}

TEST(GNSSFix, HeightAboveEllipsoid) {
    int32_t hae_ft = 0;
    ASSERT_TRUE(FixWithGeoid(true, -3250).HeightAboveEllipsoidFt(1500, hae_ft));
    EXPECT_EQ(hae_ft, 1393);
    ASSERT_TRUE(FixWithGeoid(true, 3048).HeightAboveEllipsoidFt(-200, hae_ft));
    EXPECT_EQ(hae_ft, -100);
    GNSSFix fix = FixWithGeoid(true, 3048);
    fix.altitude_msl_ft = 1000;
    ASSERT_TRUE(fix.HeightAboveEllipsoidFt(hae_ft));  // The fix's own altitude.
    EXPECT_EQ(hae_ft, 1100);
    hae_ft = 7;
    EXPECT_FALSE(FixWithGeoid(false, -3250).HeightAboveEllipsoidFt(1500, hae_ft));
    EXPECT_FALSE(FixWithGeoid(true, 100001).HeightAboveEllipsoidFt(1500, hae_ft));
    EXPECT_EQ(hae_ft, 7);  // Untouched without an answer.
    // Bounded: no overflow from an absurd MSL altitude.
    ASSERT_TRUE(FixWithGeoid(true, 100000).HeightAboveEllipsoidFt(INT32_MAX, hae_ft));
    EXPECT_EQ(hae_ft, 1000000 + 3281);
    // CentimetersToFeetRounded matches the old x25/762 half-away-from-zero rounding everywhere in range.
    for (int32_t cm = -100000; cm <= 100000; cm += 7) {
        const int32_t scaled = cm * 25;
        EXPECT_EQ(CentimetersToFeetRounded(cm), (scaled >= 0 ? scaled + 381 : scaled - 381) / 762) << cm;
    }
}

TEST(GDL90Utils, OwnshipGeometricAltitudeOnlyForGNSS) {
    SettingsManager::RxPosition rx_position;
    rx_position.gnss_altitude_ft = 3100;
    rx_position.baro_altitude_ft = 3000;
    rx_position.icao_address = 0xBEE001;
    // The tracked aircraft source has a pressure altitude in the ownship report; none of the others are ownship.
    for (auto source : {SettingsManager::RxPosition::kPositionSourceNone, SettingsManager::RxPosition::kPositionSourceFixed,
                        SettingsManager::RxPosition::kPositionSourceLowestAircraft,
                        SettingsManager::RxPosition::kPositionSourceAircraftMatchingICAO}) {
        rx_position.source = source;
        GDL90Reporter::GDL90OwnshipGeometricAltitudeData data;
        EXPECT_FALSE(GDL90Reporter::BuildOwnshipGeometricAltitudeData(data, rx_position, true,
                                                                      FixWithGeoid(true, -3250, true, 500)))
            << "source " << static_cast<int>(source);
    }
}

TEST(GDL90Utils, ModeSEmitterCategoryUsesDecodedEnum) {
    // Mode S emitter_category_raw = (TypeCode<<3)|Category (values 8–39), not a valid GDL90
    // emitter category code. The GDL90 serializer must use the decoded emitter_category enum.
    ModeSAircraft ac;
    ac.emitter_category = ADSBTypes::kEmitterCategoryHeavy;
    ac.emitter_category_raw = 37;  // TC=4, Cat=5 → raw Mode S value, wrong for GDL90.

    uint8_t buf[GDL90Reporter::kGDL90MessageMaxLenBytes];
    memset(buf, 0xFF, sizeof(buf));
    ASSERT_GT(gdl90.WriteGDL90TargetReportMessage(buf, sizeof(buf), ac, /*ownship=*/false), 19u);

    // message_buf[18] = emitter_category. No GDL90 escape bytes precede it for a zero-initialized
    // aircraft, so it maps directly to buf[19].
    EXPECT_EQ(buf[19], static_cast<uint8_t>(ADSBTypes::kEmitterCategoryHeavy));
    EXPECT_NE(buf[19], ac.emitter_category_raw);
}

// Decodes a GDL90 frame (flag bytes + byte stuffing) back into the raw message buffer so tests can assert on field
// offsets without depending on which bytes happened to need escaping. Returns the number of message bytes recovered
// (excluding the trailing 2-byte CRC), or 0 if the frame is malformed.
static uint16_t DecodeGDL90Frame(const uint8_t* frame, uint16_t frame_len, uint8_t* out, uint16_t out_len) {
    if (frame_len < 4 || frame[0] != 0x7E) return 0;
    uint16_t out_i = 0;
    for (uint16_t i = 1; i < frame_len; i++) {
        if (frame[i] == 0x7E) {                   // Closing flag.
            return (out_i >= 2) ? out_i - 2 : 0;  // Strip the trailing CRC16.
        }
        if (out_i >= out_len) return 0;
        if (frame[i] == 0x7D) {  // Escape: next byte is XORed with 0x20.
            if (++i >= frame_len) return 0;
            out[out_i++] = frame[i] ^ 0x20;
        } else {
            out[out_i++] = frame[i];
        }
    }
    return 0;  // No closing flag.
}

// Encodes a RemoteIDAircraft as a GDL90 traffic report and returns the de-escaped message buffer.
static uint16_t EncodeRemoteIDTrafficReport(const RemoteIDAircraft& aircraft, uint8_t* msg, uint16_t msg_len) {
    uint8_t frame[GDL90Reporter::kGDL90MessageMaxLenBytes];
    uint16_t frame_len = gdl90.WriteGDL90TargetReportMessage(frame, sizeof(frame), aircraft, /*ownship=*/false);
    return DecodeGDL90Frame(frame, frame_len, msg, msg_len);
}

TEST(GDL90Utils, RemoteIDTrackValidOnlyWhenDirectionValid) {
    // Remote ID reports direction independently of position, so a drone with a valid position but no direction must
    // NOT be reported as having a true track angle — otherwise a stale/default heading reads as a real track.
    RemoteIDAircraft ac(0x123456);
    ac.latitude_awb = DegToAWB(37.5f);
    ac.longitude_awb = DegToAWB(-122.3f);
    ac.direction_deg = 90.0f;  // Stale value that must not be presented as a valid track.
    ac.WriteBitFlag(RemoteIDAircraft::kBitFlagPositionValid, true);

    uint8_t msg[32];
    ASSERT_GE(EncodeRemoteIDTrafficReport(ac, msg, sizeof(msg)), 18u);
    // message_buf[12] low nibble = misc indicators; bits [1:0] are the track/heading type.
    EXPECT_EQ(msg[12] & 0b11, GDL90Reporter::GDL90TargetReportData::kMiscIndicatorTTNotValid);

    // Once a direction is actually received, the track angle is advertised as valid.
    ac.WriteBitFlag(RemoteIDAircraft::kBitFlagDirectionValid, true);
    ASSERT_GE(EncodeRemoteIDTrafficReport(ac, msg, sizeof(msg)), 18u);
    EXPECT_EQ(msg[12] & 0b11, GDL90Reporter::GDL90TargetReportData::kMiscIndicatorTTIsTrueTrackAngle);
}

TEST(GDL90Utils, RemoteIDVerticalRateUnavailableWhenNotReceived) {
    // A Remote ID Location message may omit vertical speed. That must encode as the GDL90 "not available" sentinel
    // (0x800), not as a real 0 fpm.
    RemoteIDAircraft ac(0x123456);
    ac.latitude_awb = DegToAWB(37.5f);
    ac.longitude_awb = DegToAWB(-122.3f);
    ac.WriteBitFlag(RemoteIDAircraft::kBitFlagPositionValid, true);
    ac.gnss_vertical_rate_fpm = 0;  // Default/stale: no vertical rate was ever received.

    uint8_t msg[32];
    ASSERT_GE(EncodeRemoteIDTrafficReport(ac, msg, sizeof(msg)), 18u);
    // Vertical velocity is 12 bits: low nibble of message_buf[15] (MSBs) followed by message_buf[16].
    uint16_t vertical_rate_encoded = ((msg[15] & 0x0F) << 8) | msg[16];
    EXPECT_EQ(vertical_rate_encoded, 0x800);

    // With a received vertical rate, the real value is encoded in units of 64 fpm.
    ac.gnss_vertical_rate_fpm = 640;
    ac.WriteBitFlag(RemoteIDAircraft::kBitFlagVerticalRateValid, true);
    ASSERT_GE(EncodeRemoteIDTrafficReport(ac, msg, sizeof(msg)), 18u);
    vertical_rate_encoded = ((msg[15] & 0x0F) << 8) | msg[16];
    EXPECT_EQ(vertical_rate_encoded, 640 / 64);
}
TEST(GDL90Utils, ADSLTrafficReport) {
    ADSLAircraft ac(0xBEE001 | (DecodedADSLPacket::kAddressMappingICAO << Aircraft::kAddressQualifierBitShift));
    ac.latitude_awb = DegToAWB(47.25);
    ac.longitude_awb = DegToAWB(8.5);
    ac.gnss_altitude_ft = 4921;
    ac.speed_kts = 97;
    ac.direction_deg = 90.0f;
    ac.category = DecodedADSLPacket::kCategoryGlider;
    ac.horizontal_accuracy = 5;    // 10-30 m -> NACp 9.
    ac.navigation_integrity = 10;  // 25-75 m -> NIC 9.
    ac.WriteBitFlag(ADSLAircraft::kBitFlagPositionValid, true);
    ac.WriteBitFlag(ADSLAircraft::kBitFlagDirectionValid, true);
    ac.WriteBitFlag(ADSLAircraft::kBitFlagHorizontalSpeedValid, true);
    ac.WriteBitFlag(ADSLAircraft::kBitFlagGNSSAltitudeValid, true);

    uint8_t frame[GDL90Reporter::kGDL90MessageMaxLenBytes];
    uint8_t msg[40];
    uint16_t frame_len = gdl90.WriteGDL90TargetReportMessage(frame, sizeof(frame), ac, /*ownship=*/false);
    ASSERT_GE(DecodeGDL90Frame(frame, frame_len, msg, sizeof(msg)), 28u);
    EXPECT_EQ(msg[0], 20);                                                                   // Traffic report.
    EXPECT_EQ(msg[1] & 0x0F, GDL90Reporter::GDL90TargetReportData::kAddressTypeADSBWithICAOAddress);
    EXPECT_EQ((msg[2] << 16) | (msg[3] << 8) | msg[4], 0xBEE001);
    EXPECT_EQ(msg[13], (9 << 4) | 9);                                                        // NIC, NACp.
    EXPECT_EQ(msg[12] & 0b11, GDL90Reporter::GDL90TargetReportData::kMiscIndicatorTTIsTrueTrackAngle);
    EXPECT_EQ(msg[18], ADSBTypes::kEmitterCategoryGliderSailplane);
    EXPECT_EQ(std::string(reinterpret_cast<char*>(msg + 19), 8), "BEE001  ");
    uint16_t vertical_rate_encoded = ((msg[15] & 0x0F) << 8) | msg[16];
    EXPECT_EQ(vertical_rate_encoded, 0x800);  // Not received.

    // Non-ICAO addresses (FLARM, random, manufacturer pages) are self-assigned.
    ADSLAircraft flarm(0x123456 | (DecodedADSLPacket::kAddressMappingFLARM << Aircraft::kAddressQualifierBitShift));
    flarm.WriteBitFlag(ADSLAircraft::kBitFlagPositionValid, true);
    frame_len = gdl90.WriteGDL90TargetReportMessage(frame, sizeof(frame), flarm, false);
    ASSERT_GE(DecodeGDL90Frame(frame, frame_len, msg, sizeof(msg)), 28u);
    EXPECT_EQ(msg[1] & 0x0F, GDL90Reporter::GDL90TargetReportData::kAddressTypeADSBWithSelfAssignedAddress);
}

TEST(GDL90Utils, UATTORTicksAre80Nanoseconds) {
    EXPECT_EQ(GDL90Reporter::MLAT48MHz64BitCountsToUATTORTicks(0), 0u);
    EXPECT_EQ(GDL90Reporter::MLAT48MHz64BitCountsToUATTORTicks(96), 25u);         // 2 us.
    EXPECT_EQ(GDL90Reporter::MLAT48MHz64BitCountsToUATTORTicks(48'000'000), 12'500'000u);  // 1 s.
    // Wraps at 2^24 ticks (1.342 s), also from large counts.
    EXPECT_EQ(GDL90Reporter::MLAT48MHz64BitCountsToUATTORTicks(96ull << 24), 0u);
    EXPECT_EQ(GDL90Reporter::MLAT48MHz64BitCountsToUATTORTicks((96ull << 24) * 1000 + 96), 25u);
}

// Verify a framed GDL90 message against an expected unescaped payload: checks the leading flag, the escaped payload,
// the LSB-first CRC (computed over the unescaped payload), and the trailing flag. Returns the total framed length.
static uint16_t CheckFramedGDL90Message(uint8_t* framed, uint8_t* unescaped_payload, uint16_t payload_len) {
    EXPECT_EQ(0x7E, framed[0]);  // Start flag.
    uint16_t index = 1;
    index += CheckBuffersEqualInjectEscapes(unescaped_payload, payload_len, &framed[index]);
    uint16_t crc = gdl90.CalculateGDL90CRC16(unescaped_payload, payload_len);
    uint8_t crc_bytes[2] = {static_cast<uint8_t>(crc & 0xFF), static_cast<uint8_t>(crc >> 8)};  // LSB first.
    index += CheckBuffersEqualInjectEscapes(crc_bytes, 2, &framed[index]);
    EXPECT_EQ(0x7E, framed[index++]);  // End flag.
    return index;
}

TEST(GDL90Utils, ForeFlightAHRS) {
    uint8_t buf[GDL90Reporter::kGDL90MessageMaxLenBytes];
    memset(buf, 0xFF, sizeof(buf));

    // Roll +12.3 -> 123 = 0x007B. Pitch -4.5 -> -45 = 0xFFD3. Heading 271.0 magnetic -> 2710 = 0x0A96 | 0x8000 =
    // 0x8A96. IAS/TAS invalid = 0xFFFF. All big-endian.
    ASSERT_GT(gdl90.WriteGDL90ForeFlightAHRSMessage(buf, sizeof(buf), 12.3f, -4.5f, 271.0f, /*heading_is_magnetic=*/true,
                                                    /*angle_valid=*/true),
              0u);
    uint8_t expected[] = {GDL90Reporter::kGDL90MessageIDForeFlight,
                          0x01,
                          0x00,
                          0x7B,
                          0xFF,
                          0xD3,
                          0x8A,
                          0x96,
                          0xFF,
                          0xFF,
                          0xFF,
                          0xFF};
    CheckFramedGDL90Message(buf, expected, sizeof(expected));

    // angle_valid = false -> roll/pitch = 0x7FFF, heading = 0xFFFF.
    memset(buf, 0xFF, sizeof(buf));
    ASSERT_GT(gdl90.WriteGDL90ForeFlightAHRSMessage(buf, sizeof(buf), 12.3f, -4.5f, 271.0f, true, /*angle_valid=*/false),
              0u);
    uint8_t expected_invalid[] = {GDL90Reporter::kGDL90MessageIDForeFlight,
                                  0x01,
                                  0x7F,
                                  0xFF,
                                  0x7F,
                                  0xFF,
                                  0xFF,
                                  0xFF,
                                  0xFF,
                                  0xFF,
                                  0xFF,
                                  0xFF};
    CheckFramedGDL90Message(buf, expected_invalid, sizeof(expected_invalid));

    // True (non-magnetic) heading leaves bit 15 clear: 90.0 deg -> 900 = 0x0384.
    memset(buf, 0xFF, sizeof(buf));
    ASSERT_GT(gdl90.WriteGDL90ForeFlightAHRSMessage(buf, sizeof(buf), 0.0f, 0.0f, 90.0f, /*heading_is_magnetic=*/false,
                                                    true),
              0u);
    // buf[7..8] (after start flag) hold the heading MSB/LSB. No escapes precede them for this payload.
    EXPECT_EQ(buf[7], 0x03);
    EXPECT_EQ(buf[8], 0x84);

    // Roll clamps to +180 deg -> 1800 = 0x0708.
    memset(buf, 0xFF, sizeof(buf));
    ASSERT_GT(gdl90.WriteGDL90ForeFlightAHRSMessage(buf, sizeof(buf), 250.0f, 0.0f, 0.0f, true, true), 0u);
    EXPECT_EQ(buf[3], 0x07);
    EXPECT_EQ(buf[4], 0x08);

    // Airspeed present: IAS 100 kt = 0x0064, TAS 120 kt = 0x0078.
    memset(buf, 0xFF, sizeof(buf));
    ASSERT_GT(gdl90.WriteGDL90ForeFlightAHRSMessage(buf, sizeof(buf), 0.0f, 0.0f, 0.0f, true, true, 100, 120), 0u);
    uint8_t expected_airspeed[] = {GDL90Reporter::kGDL90MessageIDForeFlight,
                                   0x01,
                                   0x00,
                                   0x00,
                                   0x00,
                                   0x00,
                                   0x80,
                                   0x00,
                                   0x00,
                                   0x64,
                                   0x00,
                                   0x78};
    CheckFramedGDL90Message(buf, expected_airspeed, sizeof(expected_airspeed));

    // Heading NAN (no heading source, e.g. magnetometer off) -> heading 0xFFFF, roll / pitch still valid.
    memset(buf, 0xFF, sizeof(buf));
    ASSERT_GT(gdl90.WriteGDL90ForeFlightAHRSMessage(buf, sizeof(buf), 12.3f, -4.5f, NAN, true, true), 0u);
    uint8_t expected_no_heading[] = {GDL90Reporter::kGDL90MessageIDForeFlight,
                                     0x01,
                                     0x00,
                                     0x7B,
                                     0xFF,
                                     0xD3,
                                     0xFF,
                                     0xFF,
                                     0xFF,
                                     0xFF,
                                     0xFF,
                                     0xFF};
    CheckFramedGDL90Message(buf, expected_no_heading, sizeof(expected_no_heading));
}

TEST(GDL90Utils, StratuxAHRS) {
    uint8_t buf[GDL90Reporter::kGDL90MessageMaxLenBytes];
    memset(buf, 0xFF, sizeof(buf));

    // Header 0x4C 0x45 0x01 0x01. Roll +12.3 -> 123 = 0x007B. Pitch -4.5 -> -45 = 0xFFD3. Heading 271.0 -> 2710 =
    // 0x0A96 (no magnetic bit, unlike the 0x65 message). All other fields invalid: 0x7FFF, except pressure altitude
    // 0xFFFF. All big-endian.
    ASSERT_GT(gdl90.WriteGDL90StratuxAHRSMessage(buf, sizeof(buf), 12.3f, -4.5f, 271.0f, /*angle_valid=*/true), 0u);
    uint8_t expected[] = {GDL90Reporter::kGDL90MessageIDStratuxAHRS,
                          0x45,
                          0x01,
                          0x01,
                          0x00,
                          0x7B,  // Roll.
                          0xFF,
                          0xD3,  // Pitch.
                          0x0A,
                          0x96,  // Heading.
                          0x7F,
                          0xFF,  // Slip/skid.
                          0x7F,
                          0xFF,  // Turn rate.
                          0x7F,
                          0xFF,  // G-load.
                          0x7F,
                          0xFF,  // Indicated airspeed.
                          0xFF,
                          0xFF,  // Pressure altitude.
                          0x7F,
                          0xFF,  // Vertical speed.
                          0x7F,
                          0xFF};  // Reserved.
    CheckFramedGDL90Message(buf, expected, sizeof(expected));

    // angle_valid = false -> roll/pitch/heading = 0x7FFF; the rest of the message is unchanged.
    memset(buf, 0xFF, sizeof(buf));
    ASSERT_GT(gdl90.WriteGDL90StratuxAHRSMessage(buf, sizeof(buf), 12.3f, -4.5f, 271.0f, /*angle_valid=*/false), 0u);
    uint8_t expected_invalid[] = {GDL90Reporter::kGDL90MessageIDStratuxAHRS,
                                  0x45,
                                  0x01,
                                  0x01,
                                  0x7F,
                                  0xFF,  // Roll invalid.
                                  0x7F,
                                  0xFF,  // Pitch invalid.
                                  0x7F,
                                  0xFF,  // Heading invalid.
                                  0x7F,
                                  0xFF,
                                  0x7F,
                                  0xFF,
                                  0x7F,
                                  0xFF,
                                  0x7F,
                                  0xFF,
                                  0xFF,
                                  0xFF,
                                  0x7F,
                                  0xFF,
                                  0x7F,
                                  0xFF};
    CheckFramedGDL90Message(buf, expected_invalid, sizeof(expected_invalid));

    // Heading NAN -> heading 0x7FFF; roll and pitch still valid.
    memset(buf, 0xFF, sizeof(buf));
    ASSERT_GT(gdl90.WriteGDL90StratuxAHRSMessage(buf, sizeof(buf), 12.3f, -4.5f, NAN, true), 0u);
    uint8_t expected_no_heading[sizeof(expected)];
    memcpy(expected_no_heading, expected, sizeof(expected));
    expected_no_heading[8] = 0x7F;
    expected_no_heading[9] = 0xFF;
    CheckFramedGDL90Message(buf, expected_no_heading, sizeof(expected_no_heading));

    // Slip/skid -2.5 deg -> -25 = 0xFFE7, turn rate +3.0 deg/s -> 30 = 0x001E, G 1.15 -> 12 (rounded 11.5) = 0x000C.
    memset(buf, 0xFF, sizeof(buf));
    ASSERT_GT(gdl90.WriteGDL90StratuxAHRSMessage(buf, sizeof(buf), 12.3f, -4.5f, 271.0f, true, -2.5f, 3.0f, 1.15f), 0u);
    uint8_t expected_extras[sizeof(expected)];
    memcpy(expected_extras, expected, sizeof(expected));
    expected_extras[10] = 0xFF;
    expected_extras[11] = 0xE7;
    expected_extras[12] = 0x00;
    expected_extras[13] = 0x1E;
    expected_extras[14] = 0x00;
    expected_extras[15] = 0x0C;
    CheckFramedGDL90Message(buf, expected_extras, sizeof(expected_extras));

    // The extras follow angle_valid: invalid attitude -> all invalid, as in expected_invalid.
    memset(buf, 0xFF, sizeof(buf));
    ASSERT_GT(gdl90.WriteGDL90StratuxAHRSMessage(buf, sizeof(buf), 12.3f, -4.5f, 271.0f, false, -2.5f, 3.0f, 1.15f), 0u);
    CheckFramedGDL90Message(buf, expected_invalid, sizeof(expected_invalid));
}

TEST(GDL90Utils, ForeFlightID) {
    uint8_t buf[GDL90Reporter::kGDL90MessageMaxLenBytes];
    memset(buf, 0xFF, sizeof(buf));

    // Defaults: serial 0xFFFF...FF, name and long name "ADSBee" (space-padded to 8 and 16), WGS-84 datum ->
    // capabilities mask 0x00000000.
    ASSERT_GT(gdl90.WriteGDL90ForeFlightIDMessage(buf, sizeof(buf)), 0u);

    uint8_t expected[39];
    uint16_t i = 0;
    expected[i++] = GDL90Reporter::kGDL90MessageIDForeFlight;
    expected[i++] = 0x00;  // Sub-ID: ID message.
    expected[i++] = 0x01;  // Version.
    for (uint16_t s = 0; s < 8; s++) expected[i++] = 0xFF;  // Serial = invalid.
    const char* name = "ADSBee  ";                          // 8 bytes, space-padded.
    for (uint16_t s = 0; s < 8; s++) expected[i++] = name[s];
    const char* long_name = "ADSBee          ";  // 16 bytes, space-padded.
    for (uint16_t s = 0; s < 16; s++) expected[i++] = long_name[s];
    expected[i++] = 0x00;  // Capabilities mask, big-endian...
    expected[i++] = 0x00;
    expected[i++] = 0x00;
    expected[i++] = 0x00;  // ...bit 0 clear = WGS-84 datum.
    ASSERT_EQ(i, 39u);
    CheckFramedGDL90Message(buf, expected, sizeof(expected));

    // Explicit names, serial and MSL datum -> capabilities mask 0x00000001.
    memset(buf, 0xFF, sizeof(buf));
    ASSERT_GT(gdl90.WriteGDL90ForeFlightIDMessage(buf, sizeof(buf), 0x0102030405060708ULL, "Winglet", "ADSBee Winglet",
                                                  false),
              0u);
    i = 3;
    for (uint16_t s = 0; s < 8; s++) expected[i++] = s + 1;
    const char* name2 = "Winglet ";
    for (uint16_t s = 0; s < 8; s++) expected[i++] = name2[s];
    const char* long_name2 = "ADSBee Winglet  ";
    for (uint16_t s = 0; s < 16; s++) expected[i++] = long_name2[s];
    expected[38] = 0x01;
    CheckFramedGDL90Message(buf, expected, sizeof(expected));
}

// Values marked invalid are sent as not available, not as their last value (issue #470).
template <typename T>
static void ExpectInvalidFieldsNotAvailable() {
    T ac;
    ac.latitude_awb = DegToAWB(37.5f);
    ac.longitude_awb = DegToAWB(-122.3f);
    ac.navigation_integrity_category = static_cast<ADSBTypes::NICRadiusOfContainment>(8);
    ac.baro_altitude_ft = 5000;
    ac.baro_vertical_rate_fpm = 640;
    ac.gnss_vertical_rate_fpm = -640;
    uint8_t frame[GDL90Reporter::kGDL90MessageMaxLenBytes];
    uint8_t msg[32];

    auto encode = [&]() {
        uint16_t frame_len = gdl90.WriteGDL90TargetReportMessage(frame, sizeof(frame), ac, /*ownship=*/false);
        ASSERT_GE(DecodeGDL90Frame(frame, frame_len, msg, sizeof(msg)), 18u);
    };
    auto vertical_rate = [&]() { return ((msg[15] & 0x0F) << 8) | msg[16]; };

    encode();
    for (int i = 5; i <= 10; i++) EXPECT_EQ(msg[i], 0) << "latitude / longitude byte " << i;
    EXPECT_EQ((msg[11] << 4) | (msg[12] >> 4), 0xFFF);  // Altitude.
    EXPECT_EQ(msg[13] >> 4, 0);                         // NIC.
    EXPECT_EQ(vertical_rate(), 0x800);

    ac.WriteBitFlag(T::kBitFlagPositionValid, true);
    ac.WriteBitFlag(T::kBitFlagBaroAltitudeValid, true);
    ac.WriteBitFlag(T::kBitFlagGNSSVerticalRateValid, true);
    encode();
    EXPECT_NE(msg[5], 0);
    EXPECT_EQ((msg[11] << 4) | (msg[12] >> 4), (5000 + 1000) / 25);
    EXPECT_EQ(msg[13] >> 4, 8);
    EXPECT_EQ(vertical_rate(), 0x1000 - 10);
    ac.WriteBitFlag(T::kBitFlagBaroVerticalRateValid, true);
    encode();
    EXPECT_EQ(vertical_rate(), 10);  // Barometric rate preferred.
}

TEST(GDL90Utils, ModeSInvalidFieldsNotAvailable) { ExpectInvalidFieldsNotAvailable<ModeSAircraft>(); }
TEST(GDL90Utils, UATInvalidFieldsNotAvailable) { ExpectInvalidFieldsNotAvailable<UATAircraft>(); }
// Encodes a Mode S or UAT aircraft as a GDL90 traffic report and returns the de-escaped message buffer.
template <typename AircraftType>
static uint16_t EncodeTrafficReport(const AircraftType& aircraft, uint8_t* msg, uint16_t msg_len) {
    uint8_t frame[GDL90Reporter::kGDL90MessageMaxLenBytes];
    uint16_t frame_len = gdl90.WriteGDL90TargetReportMessage(frame, sizeof(frame), aircraft, /*ownship=*/false);
    return DecodeGDL90Frame(frame, frame_len, msg, msg_len);
}

// Sets every "updated this interval" flag, as after a fresh position and velocity.
template <typename AircraftType>
static void SetAllUpdatedFlags(AircraftType& aircraft) {
    for (auto flag : {AircraftType::kBitFlagUpdatedBaroAltitude, AircraftType::kBitFlagUpdatedGNSSAltitude,
                      AircraftType::kBitFlagUpdatedPosition, AircraftType::kBitFlagUpdatedDirection,
                      AircraftType::kBitFlagUpdatedHorizontalSpeed, AircraftType::kBitFlagUpdatedBaroVerticalRate,
                      AircraftType::kBitFlagUpdatedGNSSVerticalRate}) {
        aircraft.WriteBitFlag(flag, true);
    }
}

TEST(GDL90Utils, ModeSTrafficMiscIndicator) {
    // Misc nibble: bit 3 airborne, bit 2 extrapolated (never: we send received data), bits 1-0 track type.
    struct Case {
        bool airborne, direction_valid;
        uint8_t misc;
    };
    for (const Case& c :
         {Case{true, true, 0x9}, Case{true, false, 0x8}, Case{false, true, 0x1}, Case{false, false, 0x0}}) {
        ModeSAircraft ac(0xA1B2C3);
        ac.SetAirGroundFromADSB(c.airborne, 1000);
        ac.WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);
        ac.WriteBitFlag(ModeSAircraft::kBitFlagDirectionValid, c.direction_valid);
        SetAllUpdatedFlags(ac);
        uint8_t msg[32];
        ASSERT_EQ(EncodeTrafficReport(ac, msg, sizeof(msg)), 28u);
        EXPECT_EQ(msg[12] & 0xF, c.misc) << "airborne " << c.airborne << " direction " << c.direction_valid;
    }
    // Air/ground not heard yet: reported airborne.
    ModeSAircraft ac(0xA1B2C3);
    uint8_t msg[32];
    ASSERT_EQ(EncodeTrafficReport(ac, msg, sizeof(msg)), 28u);
    EXPECT_EQ(msg[12] & 0xF, 0x8);
}

TEST(GDL90Utils, UATTrafficMiscIndicator) {
    struct Case {
        bool airborne, direction_valid;
        uint8_t misc;
    };
    for (const Case& c :
         {Case{true, true, 0x9}, Case{true, false, 0x8}, Case{false, true, 0x1}, Case{false, false, 0x0}}) {
        UATAircraft ac(0xA1B2C3);
        ac.WriteBitFlag(UATAircraft::kBitFlagIsAirborne, c.airborne);
        ac.WriteBitFlag(UATAircraft::kBitFlagPositionValid, true);
        ac.WriteBitFlag(UATAircraft::kBitFlagDirectionValid, c.direction_valid);
        SetAllUpdatedFlags(ac);
        uint8_t msg[32];
        ASSERT_EQ(EncodeTrafficReport(ac, msg, sizeof(msg)), 28u);
        EXPECT_EQ(msg[12] & 0xF, c.misc) << "airborne " << c.airborne << " direction " << c.direction_valid;
    }
}

// A fully known airborne aircraft, byte by byte.
TEST(GDL90Utils, ModeSTrafficReportBytes) {
    ModeSAircraft ac(0xA1B2C3);
    ac.SetAirGroundFromADSB(true, 1000);
    ac.latitude_awb = DegToAWB(37.5f);
    ac.longitude_awb = DegToAWB(-122.25f);
    ac.baro_altitude_ft = 5000;
    ac.speed_kts = 120;
    ac.direction_deg = 90.0f;
    ac.baro_vertical_rate_fpm = 640;
    ac.navigation_integrity_category = static_cast<ADSBTypes::NICRadiusOfContainment>(8);
    ac.navigation_accuracy_category_position = static_cast<ADSBTypes::NACEstimatedPositionUncertainty>(9);
    ac.emitter_category = ADSBTypes::kEmitterCategoryLight;
    strcpy(ac.callsign, "N123AB");
    for (auto flag : {ModeSAircraft::kBitFlagPositionValid, ModeSAircraft::kBitFlagBaroAltitudeValid,
                      ModeSAircraft::kBitFlagDirectionValid, ModeSAircraft::kBitFlagHorizontalSpeedValid,
                      ModeSAircraft::kBitFlagBaroVerticalRateValid}) {
        ac.WriteBitFlag(flag, true);
    }
    SetAllUpdatedFlags(ac);

    uint8_t msg[32];
    ASSERT_EQ(EncodeTrafficReport(ac, msg, sizeof(msg)), 28u);
    const uint8_t expected[28] = {20,                // Traffic report.
                                  0x00,              // No alert, ADS-B with ICAO address.
                                  0xA1, 0xB2, 0xC3,  // Address.
                                  0x1A, 0xAA, 0xAB,  // Latitude 37.5.
                                  0xA9, 0x11, 0x11,  // Longitude -122.25.
                                  0x0F, 0x09,        // Altitude 5000 ft (0x0F0), airborne, updated, true track.
                                  0x89,              // NIC 8, NACp 9.
                                  0x07, 0x80, 0x0A,  // 120 kt, +640 fpm.
                                  0x40,              // Track 90 degrees.
                                  0x01,              // Light.
                                  'N',  '1',  '2',  '3', 'A', 'B', ' ', ' ',  // Call sign, space padded.
                                  0x00};                                      // No emergency.
    for (int i = 0; i < 28; i++) {
        EXPECT_EQ(msg[i], expected[i]) << "byte " << i;
    }
}

TEST(GDL90Utils, TrafficUnknownFieldsAreInvalid) {
    // Fields never received are sent as "not available", not as stale zeros.
    ModeSAircraft mode_s(0xA1B2C3);
    mode_s.WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);
    UATAircraft uat(0xA1B2C3);
    uat.WriteBitFlag(UATAircraft::kBitFlagPositionValid, true);
    uint8_t msgs[2][32];
    ASSERT_EQ(EncodeTrafficReport(mode_s, msgs[0], sizeof(msgs[0])), 28u);
    ASSERT_EQ(EncodeTrafficReport(uat, msgs[1], sizeof(msgs[1])), 28u);
    for (auto& msg : msgs) {
        EXPECT_EQ((msg[11] << 4) | (msg[12] >> 4), 0xFFF);   // Altitude invalid.
        EXPECT_EQ((msg[14] << 4) | (msg[15] >> 4), 0xFFF);   // Horizontal velocity unavailable.
        EXPECT_EQ(((msg[15] & 0xF) << 8) | msg[16], 0x800);  // Vertical velocity unavailable.
        EXPECT_EQ(msg[12] & 0b11, 0);                        // Track not valid.
        EXPECT_EQ(memcmp(msg + 19, "        ", 8), 0);       // No call sign ("?" in the dictionary): spaces.
    }

    // GNSS vertical rate is used when there is no baro rate.
    mode_s.gnss_vertical_rate_fpm = -1280;
    mode_s.WriteBitFlag(ModeSAircraft::kBitFlagGNSSVerticalRateValid, true);
    ASSERT_EQ(EncodeTrafficReport(mode_s, msgs[0], sizeof(msgs[0])), 28u);
    EXPECT_EQ(((msgs[0][15] & 0xF) << 8) | msgs[0][16], 0xFEC);  // -20 x 64 fpm.
}

TEST(GDL90Utils, TrafficCallsignCharacters) {
    // Only 0-9, A-Z and space go out; the rest of the field is spaces.
    ModeSAircraft ac(0xA1B2C3);
    strcpy(ac.callsign, "AB#1");  // '#' marks an invalid Mode S callsign character.
    uint8_t msg[32];
    ASSERT_EQ(EncodeTrafficReport(ac, msg, sizeof(msg)), 28u);
    EXPECT_EQ(memcmp(msg + 19, "AB 1    ", 8), 0);
}

TEST(GDL90Utils, UATTrafficEmergencyCode) {
    UATAircraft ac(0xA1B2C3);
    ac.emergency_priority_status = UATAircraft::kEmergencyStatusMinimumFuel;
    uint8_t msg[32];
    ASSERT_EQ(EncodeTrafficReport(ac, msg, sizeof(msg)), 28u);
    EXPECT_EQ(msg[27] >> 4, GDL90Reporter::GDL90TargetReportData::kEmergencyPriorityCodeMinimumFuel);
    ac.emergency_priority_status = UATAircraft::kEmergencyStatusReserved;
    ASSERT_EQ(EncodeTrafficReport(ac, msg, sizeof(msg)), 28u);
    EXPECT_EQ(msg[27] >> 4, 0);
}

TEST(GDL90Utils, HeartbeatTimestampWrapsAtOneDay) {
    uint8_t buf[GDL90Reporter::kGDL90MessageMaxLenBytes];
    uint8_t msg[16];
    gdl90.utc_timing_is_valid = false;
    uint16_t len = gdl90.WriteGDL90HeartbeatMessage(buf, sizeof(buf), 2 * 86400 + 0x11234, 0, 0);  // 0x11234 = 70196 s.
    ASSERT_EQ(DecodeGDL90Frame(buf, len, msg, sizeof(msg)), 7u);
    EXPECT_EQ(msg[2] & 0x81, 0x80);  // Timestamp bit 16 set, UTC OK clear.
    EXPECT_EQ(msg[3] | (msg[4] << 8), 0x1234);
}

// #470 and #489 together: after a TC 0 report without position or altitude, a tracked target keeps its misc nibble
// (airborne, updated, true track) and sends position, NIC and altitude as not available. Frames are from bench address
// 0xBEE001 (see the ValidityFlags tests).
TEST(GDL90Utils, ModeSTrafficAfterNoPositionReport) {
    AircraftDictionary dictionary;
    auto ingest = [&](const char* hex) {
        DecodedModeSPacket packet(hex);
        ASSERT_TRUE(packet.is_valid);
        dictionary.IngestDecodedModeSPacket(packet);
    };
    ingest("8DBEE00199086519302C005D7BEE");  // Airborne velocity with a baro rate of +640 fpm.
    ModeSAircraft* ac =
        dictionary.GetAircraftPtr<ModeSAircraft>(Aircraft::ICAOToUID(0xBEE001, Aircraft::kAircraftTypeModeS), false);
    ASSERT_NE(ac, nullptr);
    ac->SetAirGroundFromADSB(true, get_time_since_boot_ms());
    ac->latitude_awb = DegToAWB(37.5f);
    ac->longitude_awb = DegToAWB(-122.3f);
    ac->navigation_integrity_category = static_cast<ADSBTypes::NICRadiusOfContainment>(8);
    ac->WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);
    ingest("8DBEE001001F00000000007564DC");  // TC 0 with altitude 5000 ft.
    ac->WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);
    uint8_t msg[32];
    ASSERT_EQ(EncodeTrafficReport(*ac, msg, sizeof(msg)), 28u);
    EXPECT_EQ(msg[12] & 0xF, 0x9);  // Airborne, updated, true track.
    EXPECT_EQ((msg[11] << 4) | (msg[12] >> 4), (5000 + 1000) / 25);
    EXPECT_EQ(msg[13] >> 4, 8);
    EXPECT_EQ(((msg[15] & 0xF) << 8) | msg[16], 10);  // +640 fpm.

    ingest("8DBEE0010000000000000045AB65");  // TC 0 without altitude.
    ingest("8DBEE001990865193000002B65E7");  // Velocity without a vertical rate.
    ASSERT_FALSE(ac->HasBitFlag(ModeSAircraft::kBitFlagPositionValid));
    ASSERT_EQ(EncodeTrafficReport(*ac, msg, sizeof(msg)), 28u);
    EXPECT_EQ(msg[12] & 0xF, 0x9);  // Still airborne, updated, true track.
    for (int i = 5; i <= 10; i++) EXPECT_EQ(msg[i], 0) << "latitude / longitude byte " << i;
    EXPECT_EQ(msg[13] >> 4, 0);                          // NIC.
    EXPECT_EQ((msg[11] << 4) | (msg[12] >> 4), 0xFFF);   // Altitude.
    EXPECT_EQ(((msg[15] & 0xF) << 8) | msg[16], 0x800);  // Vertical rate.
    EXPECT_NE((msg[14] << 4) | (msg[15] >> 4), 0xFFF);   // Speed is still valid.
}

// Three nearby aircraft whose geometric altitude is 200 ft above their pressure altitude.
static PressureAltitude PressureAltitude200Ft() {
    PressureAltitude pa;
    pa.Begin(0);
    for (int i = 0; i < 3; i++) pa.AddSample({2000, 200, 1000});
    return pa;
}

// The 12-bit altitude of a de-escaped traffic or ownship report, in feet; INT32_MIN for 0xFFF.
static int32_t ReportAltitudeFt(const uint8_t* msg) {
    uint16_t encoded = (msg[11] << 4) | (msg[12] >> 4);
    return encoded == 0xFFF ? INT32_MIN : encoded * 25 - 1000;
}

TEST(GDL90Utils, GNSSOwnshipPressureAltitudeFromNearbyADSB) {
    SettingsManager::RxPosition rx_position;
    rx_position.source = SettingsManager::RxPosition::kPositionSourceGNSS;
    rx_position.latitude_awb = DegToAWB(37.5f);
    rx_position.longitude_awb = DegToAWB(-122.0f);
    rx_position.gnss_altitude_ft = 2100;  // MSL.
    rx_position.baro_altitude_ft = 1234;  // Stale: never used for a GNSS ownship.
    GNSSFix gnss;
    gnss.geoid_separation_valid = true;
    gnss.geoid_separation_cm = -3048;  // HAE = 2100 - 100 = 2000 ft.
    const PressureAltitude pa = PressureAltitude200Ft();

    GDL90Reporter::GDL90TargetReportData data;
    ASSERT_TRUE(GDL90Reporter::BuildOwnshipReportData(data, rx_position, true, gnss, pa));
    EXPECT_EQ(data.altitude_ft, 1800);
    uint8_t frame[GDL90Reporter::kGDL90MessageMaxLenBytes];
    uint8_t msg[40];
    uint16_t frame_len = gdl90.WriteGDL90TargetReportMessage(frame, sizeof(frame), data, /*ownship=*/true);
    ASSERT_GE(DecodeGDL90Frame(frame, frame_len, msg, sizeof(msg)), 28u);
    EXPECT_EQ(ReportAltitudeFt(msg), 1800);

    // No estimate, or no height above the ellipsoid to convert: invalid, as before.
    ASSERT_TRUE(GDL90Reporter::BuildOwnshipReportData(data, rx_position, true, gnss, PressureAltitude()));
    EXPECT_EQ(data.altitude_ft, INT32_MIN);
    ASSERT_TRUE(GDL90Reporter::BuildOwnshipReportData(data, rx_position, true, GNSSFix(), pa));
    EXPECT_EQ(data.altitude_ft, INT32_MIN);

    // A tracked aircraft's own pressure altitude is used as it is.
    rx_position.source = SettingsManager::RxPosition::kPositionSourceAircraftMatchingICAO;
    ASSERT_TRUE(GDL90Reporter::BuildOwnshipReportData(data, rx_position, true, gnss, pa));
    EXPECT_EQ(data.altitude_ft, 1234);
}

TEST(GDL90Utils, RemoteIDAndADSLTrafficPressureAltitude) {
    GDL90Reporter reporter;
    RemoteIDAircraft drone(0x123456);
    drone.latitude_awb = DegToAWB(37.5f);
    drone.longitude_awb = DegToAWB(-122.3f);
    drone.gnss_altitude_ft = 2000;
    drone.WriteBitFlag(RemoteIDAircraft::kBitFlagPositionValid, true);
    drone.WriteBitFlag(RemoteIDAircraft::kBitFlagGNSSAltitudeValid, true);
    ADSLAircraft glider(0xBEE001 | (DecodedADSLPacket::kAddressMappingICAO << Aircraft::kAddressQualifierBitShift));
    glider.latitude_awb = DegToAWB(47.25);
    glider.longitude_awb = DegToAWB(8.5);
    glider.gnss_altitude_ft = 2500;
    glider.WriteBitFlag(ADSLAircraft::kBitFlagPositionValid, true);
    glider.WriteBitFlag(ADSLAircraft::kBitFlagGNSSAltitudeValid, true);

    uint8_t frame[GDL90Reporter::kGDL90MessageMaxLenBytes];
    uint8_t msg[40];
    auto altitude = [&](const auto& aircraft) {
        uint16_t frame_len = reporter.WriteGDL90TargetReportMessage(frame, sizeof(frame), aircraft, false);
        EXPECT_GE(DecodeGDL90Frame(frame, frame_len, msg, sizeof(msg)), 28u);
        return ReportAltitudeFt(msg);
    };
    // No estimate: the geometric altitude, as before.
    EXPECT_EQ(altitude(drone), 2000);
    EXPECT_EQ(altitude(glider), 2500);
    const PressureAltitude pa = PressureAltitude200Ft();
    reporter.pressure_altitude = &pa;
    EXPECT_EQ(altitude(drone), 1800);
    EXPECT_EQ(altitude(glider), 2300);
    // Without a geometric altitude: invalid.
    drone.WriteBitFlag(RemoteIDAircraft::kBitFlagGNSSAltitudeValid, false);
    EXPECT_EQ(altitude(drone), INT32_MIN);
}
