/**
 * Tests for AircraftDictionary's FixedPoolResource allocator.
 *
 * The core invariant under test: after any number of insert/erase cycles, the dictionary
 * can always accept up to kMaxNumAircraft live entries. A monotonic (non-reclaiming) allocator
 * would exhaust its pool after the first full fill and fail on the second cycle.
 */

#include <random>

#include "aircraft_dictionary.hh"
#include "crc.hh"
#include "gtest/gtest.h"
#include "hal_god_powers.hh"

// Helper: build a unique ICAO address from a slot index, avoiding collisions.
static constexpr uint32_t SlotToICAO(uint16_t i) { return (static_cast<uint32_t>(i) + 1u) * 599u; }

/**
 * Fill the dictionary to capacity and verify every insert succeeds.
 * Returns false and adds a GTest failure if any insert fails.
 */
static bool FillDictionary(AircraftDictionary& dict) {
    for (uint16_t i = 0; i < AircraftDictionary::kMaxNumAircraft; ++i) {
        ModeSAircraft aircraft(SlotToICAO(i));
        if (!dict.InsertAircraft(aircraft)) {
            ADD_FAILURE() << "InsertAircraft failed at slot " << i << " (ICAO 0x" << std::hex << SlotToICAO(i) << ")";
            return false;
        }
    }
    return true;
}

/**
 * Remove every aircraft that was inserted by FillDictionary.
 * Returns false and adds a GTest failure if any removal fails.
 */
static bool DrainDictionary(AircraftDictionary& dict) {
    for (uint16_t i = 0; i < AircraftDictionary::kMaxNumAircraft; ++i) {
        if (!dict.RemoveAircraft(SlotToICAO(i))) {
            ADD_FAILURE() << "RemoveAircraft failed at slot " << i << " (ICAO 0x" << std::hex << SlotToICAO(i) << ")";
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Test: multiple full fill → drain cycles should all succeed.
//
// With the old monotonic_buffer_resource this fails on the second cycle because
// the pool memory is never reclaimed when aircraft are erased.
// ---------------------------------------------------------------------------
TEST(AircraftDictionaryAllocator, RepeatedFillDrainCycles) {
    AircraftDictionary dict;

    constexpr int kNumCycles = 3;
    for (int cycle = 0; cycle < kNumCycles; ++cycle) {
        ASSERT_EQ(dict.GetNumAircraft(), 0) << "dictionary not empty at start of cycle " << cycle;

        ASSERT_TRUE(FillDictionary(dict)) << "fill failed on cycle " << cycle;
        EXPECT_EQ(dict.GetNumAircraft(), AircraftDictionary::kMaxNumAircraft)
            << "wrong count after fill on cycle " << cycle;

        ASSERT_TRUE(DrainDictionary(dict)) << "drain failed on cycle " << cycle;
        EXPECT_EQ(dict.GetNumAircraft(), 0) << "wrong count after drain on cycle " << cycle;
    }
}

// ---------------------------------------------------------------------------
// Test: inserting beyond capacity must fail gracefully (nullptr / false),
// never fault, and leave the dictionary in a consistent state.
// ---------------------------------------------------------------------------
TEST(AircraftDictionaryAllocator, GracefulCapacityOverflow) {
    AircraftDictionary dict;
    ASSERT_TRUE(FillDictionary(dict));
    EXPECT_EQ(dict.GetNumAircraft(), AircraftDictionary::kMaxNumAircraft);

    // Commented out after adding automatic old aircraft removal to dictionary.
    // // Attempt to insert one more aircraft — must return nullptr without crashing.
    // ModeSAircraft overflow_aircraft(0xBEEFCAFE);
    // ModeSAircraft* result = dict.InsertAircraft(overflow_aircraft);
    // EXPECT_EQ(result, nullptr) << "InsertAircraft should return nullptr when dictionary is full";

    // // The dictionary should be unchanged.
    // EXPECT_EQ(dict.GetNumAircraft(), AircraftDictionary::kMaxNumAircraft);
    // EXPECT_FALSE(dict.ContainsAircraft(Aircraft::ICAOToUID(overflow_aircraft.icao_address,
    //                                                         Aircraft::kAircraftTypeModeS)));
}

// ---------------------------------------------------------------------------
// Test: partial remove followed by refill to capacity.
//
// Removes the lower half of the aircraft, then re-inserts them. The free-list
// pool must hand out the reclaimed slots so the dictionary stays at full capacity.
// ---------------------------------------------------------------------------
TEST(AircraftDictionaryAllocator, PartialRemoveAndRefill) {
    AircraftDictionary dict;
    ASSERT_TRUE(FillDictionary(dict));

    const uint16_t kHalf = AircraftDictionary::kMaxNumAircraft / 2;

    // Remove the lower half.
    for (uint16_t i = 0; i < kHalf; ++i) {
        ASSERT_TRUE(dict.RemoveAircraft(SlotToICAO(i))) << "RemoveAircraft failed at slot " << i;
    }
    EXPECT_EQ(dict.GetNumAircraft(), AircraftDictionary::kMaxNumAircraft - kHalf);

    // Re-insert the lower half — these must succeed (pool must have reclaimed the slots).
    for (uint16_t i = 0; i < kHalf; ++i) {
        ModeSAircraft aircraft(SlotToICAO(i));
        ASSERT_NE(dict.InsertAircraft(aircraft), nullptr) << "InsertAircraft failed after partial drain at slot " << i;
    }
    EXPECT_EQ(dict.GetNumAircraft(), AircraftDictionary::kMaxNumAircraft);

    // Commented out after adding automatic old aircraft removal to dictionary.
    // // An extra aircraft must still be rejected.
    // ModeSAircraft overflow_aircraft(0xDEAD1234);
    // EXPECT_EQ(dict.InsertAircraft(overflow_aircraft), nullptr);
}

// ---------------------------------------------------------------------------
// Test: overwriting an existing aircraft does not consume a new pool slot.
// ---------------------------------------------------------------------------
TEST(AircraftDictionaryAllocator, OverwriteDoesNotExhaustPool) {
    AircraftDictionary dict;
    ASSERT_TRUE(FillDictionary(dict));

    // Overwrite every aircraft many times — no new nodes should be allocated.
    for (int pass = 0; pass < 5; ++pass) {
        for (uint16_t i = 0; i < AircraftDictionary::kMaxNumAircraft; ++i) {
            ModeSAircraft aircraft(SlotToICAO(i));
            aircraft.emitter_category = ADSBTypes::kEmitterCategoryHeavy;
            ModeSAircraft* ptr = dict.InsertAircraft(aircraft);
            ASSERT_NE(ptr, nullptr) << "Overwrite failed at pass " << pass << " slot " << i;
            EXPECT_EQ(ptr->emitter_category, ADSBTypes::kEmitterCategoryHeavy);
        }
    }
    EXPECT_EQ(dict.GetNumAircraft(), AircraftDictionary::kMaxNumAircraft);
}

// host_test builds with the RP2040's dictionary size, host_test_fpu with the ESP32's.
TEST(AircraftDictionaryAllocator, SizeMatchesProcessor) {
#ifdef HAS_FPU
    EXPECT_EQ(AircraftDictionary::kMaxNumAircraft, 200);
#else
    EXPECT_EQ(AircraftDictionary::kMaxNumAircraft, 400);
#endif
}

// Offered three times its size in Mode S and UAT aircraft, a full dictionary keeps the newest ones and never rehashes.
TEST(AircraftDictionaryAllocator, FullDictionaryKeepsNewest) {
    for (int use_config = 0; use_config < 2; use_config++) {
        AircraftDictionary::AircraftDictionaryConfig config;
        AircraftDictionary dict_default;
        AircraftDictionary dict_config(config);
        AircraftDictionary& dict = use_config ? dict_config : dict_default;
        const size_t buckets = dict.dict.bucket_count();
        EXPECT_GE(buckets, AircraftDictionary::kMaxNumAircraft);

        const uint32_t kNumOffered = 3 * AircraftDictionary::kMaxNumAircraft;
        for (uint32_t i = 0; i < kNumOffered; i++) {
            uint32_t address = 0xBEE000 + i / 2;
            if (i % 2 == 0) {
                ModeSAircraft aircraft(address);
                aircraft.last_message_timestamp_ms = i + 1;
                ASSERT_NE(dict.InsertAircraft(aircraft), nullptr) << "Mode S insert " << i;
            } else {
                UATAircraft aircraft(address);
                aircraft.last_message_timestamp_ms = i + 1;
                ASSERT_NE(dict.InsertAircraft(aircraft), nullptr) << "UAT insert " << i;
            }
            ASSERT_LE(dict.GetNumAircraft(), AircraftDictionary::kMaxNumAircraft);
        }
        EXPECT_EQ(dict.GetNumAircraft(), AircraftDictionary::kMaxNumAircraft);
        EXPECT_EQ(dict.dict.bucket_count(), buckets);

        // Only the newest kMaxNumAircraft remain.
        for (const auto& [uid, entry] : dict.dict) {
            uint32_t t = std::visit([](const Aircraft& a) { return a.last_message_timestamp_ms; }, entry);
            EXPECT_GT(t, kNumOffered - AircraftDictionary::kMaxNumAircraft);
        }
    }
}

// Overflow warnings: at most one per interval, each with the evictions since the last one.
TEST(AircraftDictionaryAllocator, OverflowWarningRateLimited) {
    AircraftDictionary dict;
    ASSERT_TRUE(FillDictionary(dict));
    EXPECT_EQ(dict.TakeOverflowEvictionsToLog(1000), 0u);  // Full but nothing removed yet.

    uint32_t next_address = 0x100000;
    auto overflow = [&](uint32_t n) {
        for (uint32_t i = 0; i < n; i++) {
            ModeSAircraft aircraft(next_address++);
            ASSERT_NE(dict.InsertAircraft(aircraft), nullptr);
        }
    };
    overflow(5);
    EXPECT_EQ(dict.TakeOverflowEvictionsToLog(2000), 5u);
    overflow(7);
    EXPECT_EQ(dict.TakeOverflowEvictionsToLog(2001), 0u);
    EXPECT_EQ(dict.TakeOverflowEvictionsToLog(2000 + AircraftDictionary::kOverflowLogIntervalMs - 1), 0u);
    overflow(3);
    EXPECT_EQ(dict.TakeOverflowEvictionsToLog(2000 + AircraftDictionary::kOverflowLogIntervalMs), 10u);
    // Nothing removed since: no warning even after the interval.
    EXPECT_EQ(dict.TakeOverflowEvictionsToLog(2000 + 3 * AircraftDictionary::kOverflowLogIntervalMs), 0u);
    overflow(1);
    EXPECT_EQ(dict.TakeOverflowEvictionsToLog(2000 + 3 * AircraftDictionary::kOverflowLogIntervalMs + 1), 1u);

    // Update() takes the count and logs it.
    overflow(2);
    dict.Update(2000 + 5 * AircraftDictionary::kOverflowLogIntervalMs);
    EXPECT_EQ(dict.TakeOverflowEvictionsToLog(2000 + 7 * AircraftDictionary::kOverflowLogIntervalMs), 0u);
}

// What a full dictionary removes.

template <typename T>
static uint32_t InsertHeardAt(AircraftDictionary& dict, uint32_t address, uint32_t last_message_timestamp_ms,
                              bool has_position) {
    T aircraft(address);
    aircraft.last_message_timestamp_ms = last_message_timestamp_ms;
    aircraft.WriteBitFlag(T::kBitFlagPositionValid, has_position);
    EXPECT_NE(dict.InsertAircraft(aircraft), nullptr);
    return aircraft.GetUID();
}

// Fills the dictionary with aircraft that have a position, heard from first_timestamp_ms on, 1 ms apart.
static void FillWithPositions(AircraftDictionary& dict, uint32_t first_timestamp_ms) {
    for (uint16_t i = dict.GetNumAircraft(); i < AircraftDictionary::kMaxNumAircraft; i++) {
        InsertHeardAt<ModeSAircraft>(dict, SlotToICAO(i), first_timestamp_ms + i, true);
    }
}

template <typename T>
class FullDictionaryTest : public ::testing::Test {};
typedef ::testing::Types<ModeSAircraft, UATAircraft, RemoteIDAircraft, ADSLAircraft> AircraftTypes;
TYPED_TEST_SUITE(FullDictionaryTest, AircraftTypes);

// Aircraft without a position go first, the longest silent of them first, though all others are silent longer.
TYPED_TEST(FullDictionaryTest, RemovesAircraftWithoutPositionFirst) {
    AircraftDictionary dict;
    const uint32_t newer = InsertHeardAt<TypeParam>(dict, 0xA00001, 9000, false);
    const uint32_t older = InsertHeardAt<TypeParam>(dict, 0xA00002, 8000, false);
    const uint32_t with_position = InsertHeardAt<TypeParam>(dict, 0xA00003, 500, true);
    FillWithPositions(dict, 1000);

    InsertHeardAt<ModeSAircraft>(dict, 0xB00001, 10000, true);
    EXPECT_FALSE(dict.ContainsAircraft(older));
    EXPECT_TRUE(dict.ContainsAircraft(newer));
    InsertHeardAt<ModeSAircraft>(dict, 0xB00002, 10001, true);
    EXPECT_FALSE(dict.ContainsAircraft(newer));

    // All have a position now: the longest silent goes.
    EXPECT_TRUE(dict.ContainsAircraft(with_position));
    InsertHeardAt<ModeSAircraft>(dict, 0xB00003, 10002, true);
    EXPECT_FALSE(dict.ContainsAircraft(with_position));
    EXPECT_EQ(dict.GetNumAircraft(), AircraftDictionary::kMaxNumAircraft);
}

// Even and odd position messages of 0x40621D.
static constexpr uint32_t kNewAddress = 0x40621D;
static const char* const kEvenPosition = "8D40621D58C382D690C8AC2863A7";
static const char* const kOddPosition = "8D40621D58C386435CC412692AD6";
// Packet time isn't local time: on the ESP32 it is the RP2040's.
static constexpr uint32_t kPacketTimeOffsetMs = 777000;

static bool Receive(AircraftDictionary& dict, const char* packet, uint32_t time_ms) {
    set_time_since_boot_ms(time_ms);
    DecodedModeSPacket decoded(const_cast<char*>(packet), 0, -80, 0,
                               static_cast<uint64_t>(time_ms + kPacketTimeOffsetMs) * 48000);
    return dict.IngestDecodedModeSPacket(decoded);
}

// A new aircraft gets its first position though all others have one and aircraft without a position keep arriving.
TEST(FullDictionary, NewAircraftGetsItsFirstPosition) {
    AircraftDictionary dict;
    FillWithPositions(dict, 60000);
    ASSERT_TRUE(Receive(dict, kEvenPosition, 70000));
    const ModeSAircraft* aircraft = dict.GetAircraftPtr<ModeSAircraft>(kNewAddress, false);
    ASSERT_NE(aircraft, nullptr);
    EXPECT_FALSE(aircraft->HasBitFlag(ModeSAircraft::kBitFlagPositionValid));

    for (uint32_t i = 0; i < 100; i++) InsertHeardAt<ModeSAircraft>(dict, 0xC00000 + i, 70001 + i, false);
    ASSERT_TRUE(Receive(dict, kOddPosition, 70500));
    aircraft = dict.GetAircraftPtr<ModeSAircraft>(kNewAddress, false);
    ASSERT_NE(aircraft, nullptr);
    EXPECT_TRUE(aircraft->HasBitFlag(ModeSAircraft::kBitFlagPositionValid));
    // The 100 took one place between them, and the new aircraft another.
    uint16_t num_with_position = 0;
    for (const auto& [uid, entry] : dict.dict) {
        num_with_position += std::get<ModeSAircraft>(entry).HasBitFlag(ModeSAircraft::kBitFlagPositionValid);
    }
    EXPECT_EQ(num_with_position, AircraftDictionary::kMaxNumAircraft - 1);
}

// One position message holds a place for kAwaitPositionMs only.
TEST(FullDictionary, SinglePositionMessageExpires) {
    // Another aircraft's message tells the dictionary the time.
    static const char* const kOtherIdentification = "8D76CE88204C9072CB48209A504D";
    for (bool expired : {false, true}) {
        AircraftDictionary dict;
        ASSERT_TRUE(Receive(dict, kEvenPosition, 70000));
        ASSERT_TRUE(Receive(dict, kOtherIdentification, 70000 + ModeSAircraft::kAwaitPositionMs + (expired ? 1 : 0)));
        ASSERT_TRUE(dict.RemoveAircraft(0x76CE88));
        FillWithPositions(dict, 60000);
        InsertHeardAt<ModeSAircraft>(dict, 0xB00001, 73000, true);
        EXPECT_EQ(dict.ContainsAircraft(kNewAddress), !expired);
        EXPECT_EQ(dict.ContainsAircraft(SlotToICAO(1)), expired);  // The longest silent with a position.
    }
}

// An aircraft that reports that it lost its position goes first, too.
TEST(FullDictionary, LostPositionCountsAsNone) {
    AircraftDictionary dict;
    FillWithPositions(dict, 1000);
    const uint32_t uid = SlotToICAO(5);
    dict.GetAircraftPtr<ModeSAircraft>(uid, false)->WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, false);
    InsertHeardAt<ModeSAircraft>(dict, 0xB00001, 9000, true);
    EXPECT_FALSE(dict.ContainsAircraft(uid));
    EXPECT_TRUE(dict.ContainsAircraft(SlotToICAO(0)));
}

// Replies of aircraft that a full dictionary removed.

// DF=4 altitude reply at 1,000 ft: its address is only in the parity field.
static DecodedModeSPacket AltitudeReply(uint32_t address, uint32_t extra_parity = 0) {
    uint8_t bytes[7] = {0x20, 0x00, 0x05, 0x10};
    const uint32_t parity = crc24(bytes, 4) ^ address ^ extra_parity;
    bytes[4] = parity >> 16;
    bytes[5] = parity >> 8;
    bytes[6] = parity;
    char hex[15];
    for (uint16_t i = 0; i < 7; i++) snprintf(hex + 2 * i, 3, "%02X", bytes[i]);
    return DecodedModeSPacket(hex);
}

enum ReplyResult { kReplyInvalid, kReplyForwardedOnly, kReplyIngested };
static ReplyResult ReceiveReply(AircraftDictionary& dict, uint32_t address, uint32_t time_ms) {
    set_time_since_boot_ms(time_ms);
    DecodedModeSPacket packet = AltitudeReply(address);
    dict.IngestDecodedModeSPacket(packet);
    if (!packet.is_valid) return kReplyInvalid;
    return packet.raw.flags & RawModeSPacket::kFlagSkipAircraftDictionary ? kReplyForwardedOnly : kReplyIngested;
}

static constexpr uint32_t kRemovedAddress = 0xA00001;

// Fills the dictionary with aircraft with a position, heard at time_ms, after removing kRemovedAddress from it.
static void FillAndRemoveOne(AircraftDictionary& dict, uint32_t time_ms) {
    set_time_since_boot_ms(time_ms);
    InsertHeardAt<ModeSAircraft>(dict, kRemovedAddress, time_ms, false);
    FillWithPositions(dict, time_ms);
    InsertHeardAt<ModeSAircraft>(dict, 0xB00001, time_ms, true);
    ASSERT_FALSE(dict.ContainsAircraft(kRemovedAddress));
    ASSERT_EQ(dict.GetNumAircraft(), AircraftDictionary::kMaxNumAircraft);
}

TEST(FullDictionary, RepliesOfRemovedAircraftAreForwarded) {
    AircraftDictionary dict;
    FillAndRemoveOne(dict, 100000);
    dict.TakeOverflowEvictionsToLog(100000);
    EXPECT_EQ(ReceiveReply(dict, kRemovedAddress, 101000), kReplyForwardedOnly);
    EXPECT_EQ(ReceiveReply(dict, kRemovedAddress + 1, 101000), kReplyInvalid);  // Never heard.
    EXPECT_EQ(ReceiveReply(dict, SlotToICAO(5), 101000), kReplyIngested);
    // The reply brings the aircraft back only into a dictionary with room, or each would remove another aircraft.
    EXPECT_FALSE(dict.ContainsAircraft(kRemovedAddress));
    ASSERT_TRUE(dict.RemoveAircraft(SlotToICAO(5)));
    EXPECT_EQ(ReceiveReply(dict, kRemovedAddress, 102000), kReplyIngested);
    EXPECT_TRUE(dict.ContainsAircraft(kRemovedAddress));
}

// Valid for as long after the last reply as the dictionary keeps an aircraft.
TEST(FullDictionary, RemovedAircraftExpire) {
    AircraftDictionary dict;
    uint32_t time_ms = 100000;
    FillAndRemoveOne(dict, time_ms);
    for (uint16_t i = 0; i < 10; i++) {
        time_ms += 58000;
        EXPECT_EQ(ReceiveReply(dict, kRemovedAddress, time_ms), kReplyForwardedOnly);
    }
    EXPECT_EQ(ReceiveReply(dict, kRemovedAddress, time_ms + 62000), kReplyInvalid);
    dict.Init();
    FillAndRemoveOne(dict, time_ms);
    dict.Init();
    EXPECT_EQ(ReceiveReply(dict, kRemovedAddress, time_ms), kReplyInvalid);
}

// A reply of a removed aircraft isn't taken for one of a tracked aircraft with an address one bit away.
TEST(FullDictionary, RepliesOfRemovedAircraftAreNotCorrected) {
    AircraftDictionary dict;
    dict.SetAddressParityCorrection(true);
    FillAndRemoveOne(dict, 100000);
    ASSERT_TRUE(dict.RemoveAircraft(SlotToICAO(7)));
    InsertHeardAt<ModeSAircraft>(dict, kRemovedAddress ^ 0x10, 100000, true);
    ASSERT_EQ(ReceiveReply(dict, kRemovedAddress ^ 0x10, 100500), kReplyIngested);  // Gives it the same altitude.
    set_time_since_boot_ms(101000);
    DecodedModeSPacket packet = AltitudeReply(kRemovedAddress);
    dict.IngestDecodedModeSPacket(packet);
    EXPECT_TRUE(packet.is_valid);
    EXPECT_EQ(packet.icao_address, kRemovedAddress);
    EXPECT_EQ(packet.num_corrected_bits, 0);
}

// Random replies match a known address by chance: 1 in 2^24 for each one known.
TEST(FullDictionary, RandomRepliesAreRarelyValid) {
    AircraftDictionary dict;
    std::mt19937 rng(17);
    set_time_since_boot_ms(100000);
    static constexpr uint32_t kNumHeard = 1000;
    for (uint32_t i = 0; i < kNumHeard; i++) InsertHeardAt<ModeSAircraft>(dict, rng() & 0xFFFFFF, 100000, false);
    uint32_t num_valid = 0;
    static constexpr uint32_t kNumReplies = 2000000;  // 119 expected.
    for (uint32_t i = 0; i < kNumReplies; i++) {
        RawModeSPacket raw;
        raw.buffer[0] = (4u << 27) | (rng() >> 5);
        raw.buffer[1] = rng() & 0xFFFFFF00;
        raw.buffer_len_bytes = RawModeSPacket::kSquitterPacketLenBytes;
        DecodedModeSPacket packet(raw);
        dict.IngestDecodedModeSPacket(packet);
        num_valid += packet.is_valid;
    }
    EXPECT_GT(num_valid, 0u);
    EXPECT_LT(num_valid, 170u);
}

// Regular blocks of addresses, as airlines have, spread over the slots like any others.
TEST(EvictedAddresses, KeepsRegularAddresses) {
    static EvictedAddresses addresses;
    for (uint32_t step = 1; step <= 256; step++) {
        addresses.Clear();
        for (uint32_t i = 0; i < 400; i++) addresses.Add(0xA00000 + i * step, 1000, 2000);
        uint32_t num_kept = 0;
        for (uint32_t i = 0; i < 400; i++) num_kept += addresses.Refresh(0xA00000 + i * step, 3000);
        EXPECT_GE(num_kept, 372u) << "step " << step;
        EXPECT_FALSE(addresses.Refresh(0x500000 + step, 3000));
    }
}

// A full set gives up its longest silent address, and the slots' time wraps without bringing old addresses back.
TEST(EvictedAddresses, ReplacesOldestAndExpires) {
    static EvictedAddresses addresses;
    for (uint32_t i = 0; i < 4 * EvictedAddresses::kNumSlots; i++) addresses.Add(i + 1, 1000, 1000);
    for (uint32_t i = 0; i < 8; i++) {
        addresses.Add(0xABC000 + i, 30000, 31000);
        EXPECT_TRUE(addresses.Refresh(0xABC000 + i, 31000));
    }
    uint32_t num_old = 0;
    for (uint32_t time_ms = 31000; time_ms < 700000; time_ms += 1000) {
        addresses.RemoveExpired(time_ms);
        if (time_ms > 95000) num_old += addresses.Refresh(7, time_ms) + addresses.Refresh(0xABC000, time_ms);
    }
    EXPECT_EQ(num_old, 0u);
}
