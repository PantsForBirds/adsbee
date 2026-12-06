#include "../application/comms/at/feed_receiver_id.hh"
#include "gtest/gtest.h"

TEST(FeedReceiverID, ParsesUUIDWithOrWithoutDashes) {
    const uint8_t want[16] = {0x01, 0x9a, 0xe1, 0x1a, 0x2b, 0x3c, 0x7d, 0x4e,
                              0x9f, 0x1a, 0x00, 0x11, 0x22, 0x33, 0x44, 0x55};
    for (const char* arg : {"019ae11a-2b3c-7d4e-9f1a-001122334455", "019AE11A2B3C7D4E9F1A001122334455"}) {
        uint8_t id[16] = {0};
        EXPECT_EQ(FeedReceiverID::Parse(arg, id), FeedReceiverID::kHex) << arg;
        for (int i = 0; i < 16; i++) EXPECT_EQ(id[i], want[i]) << arg << " " << i;
    }
}

TEST(FeedReceiverID, Parses16HexDigitsAsTheUUIDOldFirmwareSent) {
    uint8_t id[16] = {0};
    EXPECT_EQ(FeedReceiverID::Parse("BEE00123456789aB", id), FeedReceiverID::kHex);
    const uint8_t legacy[8] = {0xBE, 0xE0, 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB};
    for (int i = 0; i < 16; i++) EXPECT_EQ(id[i], legacy[i % 8]) << i;
}

TEST(FeedReceiverID, ParsesNewAndDefault) {
    uint8_t id[16] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
    EXPECT_EQ(FeedReceiverID::Parse("NEW", id), FeedReceiverID::kNew);
    EXPECT_EQ(FeedReceiverID::Parse("new", id), FeedReceiverID::kNew);
    EXPECT_EQ(FeedReceiverID::Parse("DEFAULT", id), FeedReceiverID::kDefault);
    EXPECT_EQ(FeedReceiverID::Parse("default", id), FeedReceiverID::kDefault);
    for (int i = 0; i < 16; i++) EXPECT_EQ(id[i], i + 1);
}

TEST(FeedReceiverID, RejectsBadValuesWithoutWriting) {
    uint8_t id[16] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
    for (const char* bad : {"", "BEE0012345678", "BEE00123456789ABC", "BEE00123456789AG", "BEE0-0123456789A",
                            "DEFAULTS", "DEFAUL", "NEWS", " BEE00123456789A", "019ae11a-2b3c-7d4e-9f1a-00112233445",
                            "019ae11a-2b3c-7d4e-9f1a-0011223344556", "019ae11a-2b3c-7d4e-9f1a-00112233445g"}) {
        EXPECT_EQ(FeedReceiverID::Parse(bad, id), FeedReceiverID::kInvalid) << bad;
    }
    for (int i = 0; i < 16; i++) EXPECT_EQ(id[i], i + 1);
}
