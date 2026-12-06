#include <cstring>
#include <set>
#include <string>

#include "gtest/gtest.h"
#include "uuid.hh"

static std::string Str(const uint8_t id[UUID::kNumBytes]) {
    char buf[UUID::kStrLen + 1];
    UUID::ToStr(id, buf);
    return buf;
}

TEST(UUID, V7HasTimestampVersionAndVariant) {
    uint8_t random[UUID::kNumRandomBytes];
    memset(random, 0xFF, sizeof(random));
    uint8_t id[UUID::kNumBytes];
    UUID::MakeV7(0x019AE11A2B3CULL, random, id);
    EXPECT_EQ(Str(id), "019ae11a-2b3c-7fff-bfff-ffffffffffff");
    memset(random, 0x00, sizeof(random));
    UUID::MakeV7(0x019AE11A2B3CULL, random, id);
    EXPECT_EQ(Str(id), "019ae11a-2b3c-7000-8000-000000000000");
    // Only the low 48 bits of the timestamp are used.
    UUID::MakeV7(0xFFFF019AE11A2B3CULL, random, id);
    EXPECT_EQ(Str(id), "019ae11a-2b3c-7000-8000-000000000000");
}

TEST(UUID, V7KeepsEveryRandomBitButTheVersionAndVariant) {
    uint8_t random[UUID::kNumRandomBytes] = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0, 0x0F, 0x1A};
    uint8_t id[UUID::kNumBytes];
    UUID::MakeV7(1725667200000ULL, random, id);
    EXPECT_EQ(Str(id), "0191c9c7-cc00-7234-9678-9abcdef00f1a");
}

TEST(UUID, FromReceiverIDIsTheReceiverIDTwice) {
    const uint8_t receiver_id[UUID::kReceiverIDNumBytes] = {0x0b, 0xee, 0x00, 0x03, 0x81, 0x72, 0xd1, 0x8c};
    uint8_t id[UUID::kNumBytes];
    UUID::FromReceiverID(receiver_id, id);
    EXPECT_EQ(Str(id), "0bee0003-8172-d18c-0bee-00038172d18c");
}

TEST(UUID, DaysFromCivil) {
    EXPECT_EQ(UUID::DaysFromCivil(1970, 1, 1), 0);
    EXPECT_EQ(UUID::DaysFromCivil(2000, 3, 1), 11017);
    EXPECT_EQ(UUID::DaysFromCivil(2024, 2, 29), 19782);
    EXPECT_EQ(UUID::DaysFromCivil(2026, 12, 6), 20793);
}
