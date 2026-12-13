#include <cmath>
#include <cstdint>
#include <random>

#include "../application/tl_duty_learner.hh"
#include "gtest/gtest.h"

namespace {

// Between-frame comparator HI fraction at a TL offset: Gaussian noise around LEVEL with width sigma_mv (in offset mV),
// as measured on 1090U boards (t-2083: rev D sigma ~534 mV, rev G ~208 mV).
double DutyAt(int offset_mv, double sigma_mv) { return 0.5 * std::erfc(offset_mv / (sigma_mv * std::sqrt(2.0))); }

// Offset where DutyAt() equals target (permille).
double OffsetForDuty(double target_permille, double sigma_mv) {
    double lo = 0, hi = 5000;
    for (int i = 0; i < 60; i++) {
        double mid = (lo + hi) / 2;
        (DutyAt(static_cast<int>(mid), sigma_mv) * 1000 > target_permille ? lo : hi) = mid;
    }
    return hi;
}

struct LearnRun {
    int result_mv = 0;
    int seconds = 0;
};

/**
 * Runs learning to the end. samples_per_second(second) reads per second; reads come in correlated bursts, so the
 * binomial draw uses 1/8 of them and scales up.
 */
template <typename Samples>
LearnRun RunLearning(TLDutyLearner &learner, const TLDutyLearner::Config &config, double sigma_mv, uint32_t seed,
                Samples samples_per_second) {
    std::mt19937 rng(seed);
    LearnRun run;
    int offset = learner.Start(config);
    while (learner.IsActive() && run.seconds < 10000) {
        uint32_t n = samples_per_second(run.seconds);
        uint32_t hi = 8 * std::binomial_distribution<uint32_t>(n / 8, DutyAt(offset, sigma_mv))(rng);
        offset = learner.Update(n, hi);
        EXPECT_GE(offset, learner.GetConfig().min_offset_mv);
        EXPECT_LE(offset, learner.GetConfig().max_offset_mv);
        run.seconds++;
    }
    EXPECT_FALSE(learner.IsActive());
    run.result_mv = offset;
    EXPECT_EQ(offset, learner.GetResultOffsetMV());
    return run;
}

uint32_t Normal(int) { return 32000; }  // 1000 noise floor samples per second, 32 reads each.

}  // namespace

TEST(TLDutyLearner, NoisyBoardLandsAtTargetDuty) {
    // Rev D board (attic-bee): the target lies inside the bounds.
    TLDutyLearner::Config config;
    double expected = OffsetForDuty(config.target_permille, 534);  // ~553 mV.
    for (uint32_t seed = 1; seed <= 20; seed++) {
        TLDutyLearner learner;
        LearnRun run = RunLearning(learner, config, 534, seed, Normal);
        // Duty estimates carry ~0.4 % noise (~10 mV of offset near the target); a flipped judgment costs one step.
        EXPECT_NEAR(run.result_mv, expected, 25) << "seed " << seed;
        EXPECT_LE(run.seconds, 40);
        EXPECT_GE(learner.GetStep(), 3);
    }
}

TEST(TLDutyLearner, QuietBoardStopsAtFloor) {
    // Rev G board on a quiet bench: 15 % would be ~265 mV, below the 450 mV floor.
    TLDutyLearner::Config config;
    TLDutyLearner learner;
    LearnRun run = RunLearning(learner, config, 208, 7, Normal);
    EXPECT_EQ(run.result_mv, 450);
    EXPECT_EQ(learner.GetStep(), 1);  // Only the floor was judged.
    EXPECT_LE(run.seconds, 3);
}

TEST(TLDutyLearner, VeryNoisyBoardStopsAtCap) {
    TLDutyLearner::Config config;
    TLDutyLearner learner;
    LearnRun run = RunLearning(learner, config, 2000, 3, Normal);
    EXPECT_EQ(run.result_mv, 900);
    EXPECT_EQ(learner.GetStep(), 2);  // Floor, then cap.
}

TEST(TLDutyLearner, CustomTargetAndBounds) {
    TLDutyLearner::Config config;
    config.target_permille = 50;
    config.min_offset_mv = 300;
    config.max_offset_mv = 1200;
    double expected = OffsetForDuty(50, 534);  // ~878 mV.
    TLDutyLearner learner;
    LearnRun run = RunLearning(learner, config, 534, 11, Normal);
    EXPECT_NEAR(run.result_mv, expected, 20);
}

TEST(TLDutyLearner, BusyReceiverMeasuresLonger) {
    // Few between-frame samples (receiver busy): each candidate keeps measuring until it has min_samples.
    TLDutyLearner::Config config;
    TLDutyLearner learner;
    LearnRun run = RunLearning(learner, config, 534, 5, [](int) { return 500u; });
    EXPECT_NEAR(run.result_mv, OffsetForDuty(config.target_permille, 534), 40);
    EXPECT_GT(run.seconds, 30);  // Normal sampling finishes in ~24 s.
}

TEST(TLDutyLearner, NoSamplesErrsHigh) {
    // No between-frame samples at all: candidates count as above target, so learning ends at the cap, in bounded time.
    TLDutyLearner::Config config;
    TLDutyLearner learner;
    LearnRun run = RunLearning(learner, config, 534, 9, [](int) { return 0u; });
    EXPECT_EQ(run.result_mv, 900);
    EXPECT_LE(run.seconds, 2 * (config.settle_seconds + config.measure_seconds + config.max_extra_seconds));
    EXPECT_EQ(learner.GetLastDutyPermille(), 1000);
}

TEST(TLDutyLearner, SettleSecondIsNotCounted) {
    // A huge HI count in the settle second must not move the judgment.
    TLDutyLearner::Config config;
    TLDutyLearner learner;
    EXPECT_EQ(learner.Start(config), 450);
    EXPECT_EQ(learner.Update(32000, 32000), 450);  // Settle second: ignored.
    EXPECT_EQ(learner.Update(32000, 0), 450);      // Measured 1 of 2.
    EXPECT_EQ(learner.Update(32000, 0), 450);      // Judged: meets the target at the floor.
    EXPECT_FALSE(learner.IsActive());
    EXPECT_EQ(learner.GetResultOffsetMV(), 450);
    EXPECT_EQ(learner.GetLastDutyPermille(), 0);
}

TEST(TLDutyLearner, StopAndRestart) {
    TLDutyLearner::Config config;
    TLDutyLearner learner;
    learner.Start(config);
    learner.Update(32000, 16000);
    learner.Stop();
    EXPECT_FALSE(learner.IsActive());
    EXPECT_EQ(learner.Update(32000, 0), learner.GetResultOffsetMV());  // Idle: no change.
    LearnRun run = RunLearning(learner, config, 534, 2, Normal);
    EXPECT_NEAR(run.result_mv, OffsetForDuty(config.target_permille, 534), 25);
}

TEST(TLDutyLearner, InvertedBoundsCollapse) {
    TLDutyLearner::Config config;
    config.min_offset_mv = 700;
    config.max_offset_mv = 500;
    TLDutyLearner learner;
    LearnRun run = RunLearning(learner, config, 534, 4, Normal);
    EXPECT_EQ(run.result_mv, 700);
}
