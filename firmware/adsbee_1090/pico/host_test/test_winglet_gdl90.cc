#include <math.h>

#include <vector>

#include "ahrs_source.hh"
#include "board_identity.hh"
#include "gdl90_utils.hh"
#include "gtest/gtest.h"
#include "hal_god_powers.hh"
#include "winglet_gdl90.hh"

namespace {

class FakeAHRS : public AHRSSource {
   public:
    // A fresh fused sample now.
    void Sample() { sample_us = get_time_since_boot_us(); }

    bool IsAttitudeValid() const override { return attitude_valid; }
    float GetRollDeg() const override { return 10.f; }
    float GetPitchDeg() const override { return -5.f; }
    float GetHeadingDeg() const override { return 90.f; }
    bool IsHeadingValid() const override { return true; }
    float GetTrackHeadingDeg() const override { return 92.f; }
    bool IsTrackHeadingValid() const override { return true; }
    float GetSlipSkidDeg() const override { return NAN; }
    float GetTurnRateDps() const override { return NAN; }
    float GetGLoad() const override { return NAN; }

    bool has_attitude = true;
    bool attitude_valid = true;
    uint64_t sample_us = 0;

   protected:
    bool HasAttitude() const override { return has_attitude; }
    uint64_t LastFusedSampleUs() const override { return sample_us; }
};

struct Sent {
    uint8_t id;
    uint8_t sub_id;
};
std::vector<Sent> sent;
void Record(const uint8_t* buf, uint16_t len) {
    ASSERT_GE(len, 3);
    EXPECT_EQ(buf[0], GDL90Reporter::kGDL90FlagByte);
    sent.push_back({buf[1], buf[2]});
}

bool IsAHRS(const Sent& s) {
    return s.id == GDL90Reporter::kGDL90MessageIDStratuxAHRS ||
           (s.id == GDL90Reporter::kGDL90MessageIDForeFlight && s.sub_id == GDL90Reporter::kGDL90ForeFlightSubIDAHRS);
}

class WingletGDL90Test : public ::testing::Test {
   protected:
    void SetUp() override {
        static uint32_t start_ms = 0;  // Each test starts well after the previous one's last AHRS message.
        start_ms += 100000;
        t_ms = start_ms;
        set_time_since_boot_ms(t_ms);
        ahrs.Sample();
        WingletGDL90::SetSources(&ahrs, nullptr);
        BoardIdentity::Set(SettingsManager::DeviceInfo::kPNADSBeeWinglet, 'A', 1);
        sent.clear();
    }
    void TearDown() override {
        WingletGDL90::SetSources(nullptr, nullptr);
        BoardIdentity::Set(0, '\0', SettingsManager::DeviceInfo::kSerialNumberInvalid);
    }
    // Advances the clock, as the main loop does.
    void Advance(uint32_t ms) {
        t_ms += ms;
        set_time_since_boot_ms(t_ms);
    }
    // Total bytes WriteMessage() writes for both messages at the current time.
    uint16_t WriteBoth() {
        uint8_t buf[WingletGDL90::kMaxMessageLenBytes];
        uint16_t total = 0;
        for (uint16_t i = 0; i < WingletGDL90::kNumMessages; i++) {
            total += WingletGDL90::WriteMessage(gdl90, t_ms, i, buf, sizeof(buf));
        }
        return total;
    }
    // Runs Report() every 10 ms for duration_ms, with a fresh sample each loop if sampling.
    void RunLoop(uint32_t duration_ms, bool output_on, bool sampling = true) {
        for (uint32_t elapsed = 0; elapsed < duration_ms; elapsed += 10) {
            Advance(10);
            if (sampling) ahrs.Sample();
            WingletGDL90::Report(gdl90, t_ms, output_on, Record);
        }
    }

    GDL90Reporter gdl90;
    FakeAHRS ahrs;
    uint32_t t_ms = 0;
};

}  // namespace

TEST_F(WingletGDL90Test, ValidFreshSourceWritesBothAHRSMessages) {
    uint8_t buf[WingletGDL90::kMaxMessageLenBytes];
    Advance(10);
    ahrs.Sample();
    uint16_t len = WingletGDL90::WriteMessage(gdl90, t_ms, 0, buf, sizeof(buf));
    ASSERT_GT(len, 0);
    EXPECT_EQ(buf[1], GDL90Reporter::kGDL90MessageIDStratuxAHRS);
    len = WingletGDL90::WriteMessage(gdl90, t_ms, 1, buf, sizeof(buf));
    ASSERT_GT(len, 0);
    EXPECT_EQ(buf[1], GDL90Reporter::kGDL90MessageIDForeFlight);
    EXPECT_EQ(buf[2], GDL90Reporter::kGDL90ForeFlightSubIDAHRS);
}

TEST_F(WingletGDL90Test, NoSourceWritesNothing) {
    WingletGDL90::SetSources(nullptr, nullptr);
    Advance(1000);
    EXPECT_EQ(WriteBoth(), 0);
}

TEST_F(WingletGDL90Test, InvalidSourceWritesNothing) {
    ahrs.has_attitude = false;
    Advance(1000);
    ahrs.Sample();
    EXPECT_FALSE(ahrs.IsValid());
    EXPECT_EQ(WriteBoth(), 0);
    ahrs.has_attitude = true;
    EXPECT_GT(WriteBoth(), 0);
}

TEST_F(WingletGDL90Test, NoSampleYetWritesNothing) {
    ahrs.sample_us = 0;
    Advance(1000);
    EXPECT_FALSE(ahrs.IsValid());
    EXPECT_EQ(WriteBoth(), 0);
}

TEST_F(WingletGDL90Test, StaleSourceStopsAndResumesWithAFreshSample) {
    Advance(1000);
    ahrs.Sample();
    // Exactly the timeout old: still valid.
    set_time_since_boot_us(ahrs.sample_us + AHRSSource::kStaleTimeoutUs);
    EXPECT_TRUE(ahrs.IsValid());
    // One microsecond later: stalled.
    set_time_since_boot_us(ahrs.sample_us + AHRSSource::kStaleTimeoutUs + 1);
    EXPECT_FALSE(ahrs.IsValid());
    t_ms = get_time_since_boot_ms();
    EXPECT_EQ(WriteBoth(), 0);
    Advance(5000);  // Stays off while no samples arrive.
    EXPECT_EQ(WriteBoth(), 0);
    ahrs.Sample();  // Samples return.
    EXPECT_TRUE(ahrs.IsValid());
    EXPECT_GT(WriteBoth(), 0);
}

TEST_F(WingletGDL90Test, StalledIMUStopsReport) {
    RunLoop(1000, /*output_on=*/true);
    EXPECT_GE(sent.size(), 8u);  // 5 Hz x 2 messages.
    RunLoop(150, true);          // Last samples; at most one more pair carries them.
    sent.clear();
    RunLoop(2000, true, /*sampling=*/false);
    size_t stale_sent = sent.size();
    EXPECT_LE(stale_sent, 2u);  // Only the pair due within the timeout of the last sample.
    sent.clear();
    RunLoop(5000, true, /*sampling=*/false);
    EXPECT_TRUE(sent.empty());
    RunLoop(1000, true);  // Samples return: messages resume.
    EXPECT_GE(sent.size(), 8u);
}

TEST_F(WingletGDL90Test, AttitudeMomentarilyInvalidIsStillSent) {
    ahrs.attitude_valid = false;  // Sent with invalid (0x7FFF / 0xFFFF) fields, as before.
    Advance(1000);
    ahrs.Sample();
    EXPECT_GT(WriteBoth(), 0);
}

TEST_F(WingletGDL90Test, WingletSendsAHRSAt5HzWithGDL90OutputOn) {
    RunLoop(2000, /*output_on=*/true);
    size_t stratux = 0, foreflight = 0;
    for (const Sent& s : sent) {
        ASSERT_TRUE(IsAHRS(s));
        if (s.id == GDL90Reporter::kGDL90MessageIDStratuxAHRS) stratux++;
        else foreflight++;
    }
    EXPECT_NEAR(stratux, 10u, 1u);
    EXPECT_EQ(foreflight, stratux);
}

TEST_F(WingletGDL90Test, NoAHRSWithGDL90OutputOff) {
    RunLoop(2000, /*output_on=*/false);
    EXPECT_TRUE(sent.empty());
}

TEST_F(WingletGDL90Test, NonWingletBoardsNeverSendAHRS) {
    const uint32_t kOtherBoards[] = {
        0,  // Unknown board (no part code).
        SettingsManager::DeviceInfo::kPNADSBee1090,
        SettingsManager::DeviceInfo::kPNADSBee1090U,
        SettingsManager::DeviceInfo::kPNADSBee1090UIndoorPoEFeeder,
        SettingsManager::DeviceInfo::kPNADSBeem1090,
        SettingsManager::DeviceInfo::kPNADSBeem1090EvalBoard,
        SettingsManager::DeviceInfo::kPNGS3MPoE,
    };
    for (uint32_t part_number : kOtherBoards) {
        BoardIdentity::Set(part_number, 'A', 1);
        // A valid, fresh attitude source and the GDL90 output on: only the board gate stops the messages.
        RunLoop(2000, /*output_on=*/true);
        EXPECT_TRUE(sent.empty()) << "part number " << part_number;
    }
}
