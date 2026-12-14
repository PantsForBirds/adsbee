#include "tl_learner.hh"

int TLLearner::Start(const Config &config) {
    config_ = config;
    if (config_.max_offset_mv < config_.min_offset_mv) config_.max_offset_mv = config_.min_offset_mv;
    if (config_.resolution_mv < 1) config_.resolution_mv = 1;
    if (config_.measure_seconds < 1) config_.measure_seconds = 1;
    if (config_.target_permille > 1000) config_.target_permille = 1000;
    step_ = 0;
    last_duty_permille_ = 0;
    low_mv_ = config_.min_offset_mv;
    high_mv_ = config_.max_offset_mv;
    result_mv_ = config_.min_offset_mv;
    phase_ = Phase::kCheckMin;  // kIdle -> kCheckMin: try the floor first.
    Begin(config_.min_offset_mv);
    return candidate_mv_;
}

// New candidate in the current phase: restart its settle/measure clock and its counts.
void TLLearner::Begin(int offset_mv) {
    candidate_mv_ = offset_mv;
    seconds_ = 0;
    samples_ = 0;
    hi_samples_ = 0;
}

// Learning done: any phase -> kIdle with the result applied.
void TLLearner::Finish(int offset_mv) {
    result_mv_ = offset_mv;
    candidate_mv_ = offset_mv;
    phase_ = Phase::kIdle;
}

int TLLearner::Update(uint32_t samples, uint32_t hi_samples) {
    if (phase_ == Phase::kIdle) return result_mv_;

    seconds_++;
    if (seconds_ <= config_.settle_seconds) return candidate_mv_;  // Offset (and LEVEL) settling: not counted.
    samples_ += samples;
    hi_samples_ += hi_samples < samples ? hi_samples : samples;
    uint16_t measured = seconds_ - config_.settle_seconds;
    if (measured < config_.measure_seconds) return candidate_mv_;
    if (samples_ < config_.min_samples && measured < config_.measure_seconds + config_.max_extra_seconds) {
        return candidate_mv_;  // Too few between-frame samples yet: keep measuring.
    }

    // Judge the candidate. With no samples at all (receiver busy the whole time), call it above target: that errs
    // toward a higher offset.
    bool meets = samples_ > 0 && static_cast<uint64_t>(hi_samples_) * 1000u <=
                                     static_cast<uint64_t>(config_.target_permille) * samples_;
    last_duty_permille_ =
        samples_ > 0 ? static_cast<uint16_t>(static_cast<uint64_t>(hi_samples_) * 1000u / samples_) : 1000;
    step_++;

    // Phase transitions: only here, once per judged candidate.
    switch (phase_) {
        case Phase::kCheckMin:
            if (meets) {
                Finish(config_.min_offset_mv);  // kCheckMin -> kIdle. Quiet: the floor already meets the target.
            } else if (config_.max_offset_mv <= config_.min_offset_mv) {
                Finish(config_.min_offset_mv);  // kCheckMin -> kIdle. No room to search.
            } else {
                low_mv_ = config_.min_offset_mv;
                phase_ = Phase::kCheckMax;  // kCheckMin -> kCheckMax: try the cap.
                Begin(config_.max_offset_mv);
            }
            break;
        case Phase::kCheckMax:
            if (!meets) {
                Finish(config_.max_offset_mv);  // kCheckMax -> kIdle. Very noisy: stop at the cap.
            } else {
                high_mv_ = config_.max_offset_mv;
                phase_ = Phase::kBisect;  // kCheckMax -> kBisect: the answer lies in (min, max].
                Begin(low_mv_ + (high_mv_ - low_mv_) / 2);
            }
            break;
        case Phase::kBisect:
            if (meets) {
                high_mv_ = candidate_mv_;
            } else {
                low_mv_ = candidate_mv_;
            }
            if (high_mv_ - low_mv_ <= config_.resolution_mv) {
                Finish(high_mv_);  // kBisect -> kIdle at the lowest offset known to meet the target.
            } else {
                Begin(low_mv_ + (high_mv_ - low_mv_) / 2);
            }
            break;
        default:
            break;
    }
    return candidate_mv_;
}
