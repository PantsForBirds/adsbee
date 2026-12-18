#pragma once

#include <cstdint>

/**
 * Learns the trigger level offset from the comparator's duty between frames.
 *
 * On noise alone the comparator output is HI for a fraction of the time that falls steeply as the offset rises, and
 * how fast it falls depends on the board (the noise bandwidth at the comparator differs between hardware revisions)
 * and the site. This learner finds the lowest offset in [min_offset_mv, max_offset_mv] whose between-frame HI fraction
 * is at most target_permille, by bisection: the duty is monotonic in the offset, so about eight candidates suffice.
 * Each candidate gets settle_seconds (not counted) and then measure_seconds of duty samples. A candidate without
 * enough samples (receiver too busy to sample between frames) is measured for longer, up to max_extra_seconds.
 *
 * Hardware free: the caller counts comparator reads (total and HI) taken between frames, calls Update() once per
 * second with the counts of the second that just ended, and applies the returned offset.
 *
 * The current phase is stored in phase_ and changes in only four places: Start() (kIdle -> kCheckMin), Update() when
 * it judges a candidate (kCheckMin -> kCheckMax -> kBisect), Finish() (-> kIdle, learning done) and Stop() (-> kIdle,
 * an offset was set). Within a phase, seconds_ counts the current candidate's settle and measure seconds.
 */
class TLLearner {
   public:
    struct Config {
        uint16_t target_permille = 150;  // Between-frame comparator HI fraction to stay at or below (15.0 %).
        int min_offset_mv = 450;         // Never lower: a quiet unit stops here (rev G: +1.4 dB vs 600).
        int max_offset_mv = 900;         // Never higher: a very noisy unit stops here.
        uint16_t resolution_mv = 10;     // Bisection ends when the bracket is this narrow.
        uint16_t settle_seconds = 1;     // Per candidate, not counted.
        uint16_t measure_seconds = 2;    // Per candidate.
        uint16_t max_extra_seconds = 8;  // Extra measuring per candidate while samples are short.
        uint32_t min_samples = 2000;     // Comparator reads needed to judge a candidate.
    };

    enum class Phase : uint8_t {
        kIdle,      // Not learning (never started, done, or stopped by setting an offset).
        kCheckMin,  // Trying min_offset_mv. Meets the target: done at min. Else -> kCheckMax.
        kCheckMax,  // Trying max_offset_mv. Above the target: done at max. Else -> kBisect.
        kBisect,    // Trying the middle of [low_mv_, high_mv_]. Done once the bracket is resolution_mv or narrower.
    };

    /**
     * Begins learning. The first candidate is min_offset_mv.
     * @param[in] config Target, bounds and timing.
     * @retval Offset to use for the next second.
     */
    int Start(const Config &config);

    /**
     * Ends learning early (any phase -> kIdle). The caller keeps whatever offset it applies.
     */
    void Stop() { phase_ = Phase::kIdle; }

    /**
     * Called once per second while learning. Moves to the next candidate (and maybe the next phase) once the current
     * one has settled and has been measured long enough; otherwise returns the same candidate.
     * @param[in] samples Comparator reads taken between frames during the second that just ended.
     * @param[in] hi_samples Of those, reads that were HI.
     * @retval Offset to use for the next second (the learned offset once learning is done).
     */
    int Update(uint32_t samples, uint32_t hi_samples);

    bool IsActive() const { return phase_ != Phase::kIdle; }
    Phase GetPhase() const { return phase_; }
    int GetCandidateOffsetMV() const { return candidate_mv_; }
    /** Offset learned (valid once IsActive() is false after a Start()). */
    int GetResultOffsetMV() const { return result_mv_; }
    /** Candidates judged so far. */
    uint16_t GetStep() const { return step_; }
    /** HI fraction of the last judged candidate, in permille (0 before the first). */
    uint16_t GetLastDutyPermille() const { return last_duty_permille_; }
    const Config &GetConfig() const { return config_; }

   private:
    void Begin(int offset_mv);
    void Finish(int offset_mv);

    Config config_;
    Phase phase_ = Phase::kIdle;
    int candidate_mv_ = 0;
    int result_mv_ = 0;
    int low_mv_ = 0;   // Highest offset known to be above target (or min, untested).
    int high_mv_ = 0;  // Lowest offset known to meet the target.
    uint16_t seconds_ = 0;  // Seconds spent on the current candidate.
    uint16_t step_ = 0;
    uint16_t last_duty_permille_ = 0;
    uint32_t samples_ = 0;
    uint32_t hi_samples_ = 0;
};
