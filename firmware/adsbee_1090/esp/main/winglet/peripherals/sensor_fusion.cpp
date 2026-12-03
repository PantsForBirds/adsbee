#include "sensor_fusion.hh"

#include <algorithm>
#include <cmath>

#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

static const char* kTag = "SensorFusion";

namespace {

constexpr float kPi    = 3.14159265358979323846f;
constexpr float kTwoPi = 2.0f * kPi;
constexpr float kRad2Deg = 57.2957795130823f;
constexpr float kDeg2Rad = 1.0f / kRad2Deg;
constexpr float kGravityMps2 = 9.80665f;
constexpr size_t kFifoBatch = 16;  // FIFO samples per Lsm6dsv::ReadFifo() call
constexpr const char* kNvsNamespace = "ahrs";
constexpr const char* kNvsGyroBiasKey = "gyro_bias";
constexpr uint32_t kNvsGyroBiasMagic = 0x41485231;  // "AHR1"
struct GyroBiasRecord {
  uint32_t magic;
  float bias_dps[3];
};

// Wrap an angle (radians) to [-pi, pi].
float WrapPi(float a) {
  a = fmodf(a + kPi, kTwoPi);
  if (a < 0.0f) a += kTwoPi;
  return a - kPi;
}

// Wrap degrees to [-180, 180).
float Wrap180(float d) {
  d = fmodf(d + 180.0f, 360.0f);
  if (d < 0.0f) d += 360.0f;
  return d - 180.0f;
}

// Wrap degrees to [0, 360).
float Wrap360(float d) {
  d = fmodf(d, 360.0f);
  if (d < 0.0f) d += 360.0f;
  return d;
}

// Roll (rotation about body X) from a body->world quaternion {w,x,y,z}.
float QuatRoll(const glm::quat& q) {
  return atan2f(2.0f * (q.w * q.x + q.y * q.z),
                1.0f - 2.0f * (q.x * q.x + q.y * q.y));
}

// Pitch (rotation about body Y), with gimbal-lock clamp.
float QuatPitch(const glm::quat& q) {
  float s = 2.0f * (q.w * q.y - q.z * q.x);
  s = std::clamp(s, -1.0f, 1.0f);
  return asinf(s);
}

// Yaw (rotation about world Z) from a body->world quaternion.
float QuatYaw(const glm::quat& q) {
  return atan2f(2.0f * (q.w * q.z + q.x * q.y),
                1.0f - 2.0f * (q.y * q.y + q.z * q.z));
}

}  // namespace

SensorFusion::SensorFusion(Lsm6dsv& imu, Mmc5603& mag, const Config& config)
    : imu_(imu), mag_(mag), config_(config) {
  ResetCalibration();
}

void SensorFusion::ResetCalibration() {
  // Seed min/max to extremes so real samples immediately set them; offsets start
  // at the configured seed. yaw_offset_ is intentionally left untouched.
  for (int k = 0; k < 3; ++k) {
    mag_min_[k] = 1e9f;
    mag_max_[k] = -1e9f;
    offset_[k]  = config_.seed_offset_g[k];
  }
  calibrated_ = false;
}

glm::vec3 SensorFusion::RemapMag(const glm::vec3& raw) const {
  return config_.mag_to_imu * raw;
}

// Convert the LSM6DSV SFLP "game rotation vector" to the aircraft attitude quaternion consumed by
// the standard aerospace ZYX extractors (QuatRoll/QuatPitch/QuatYaw above).
//
// The SFLP quaternion is ALREADY a body->world attitude quaternion suitable for those extractors:
// it must be fed in RAW, with NO conjugation and NO frame relabel. This is confirmed by a proven
// LSM6DSV SFLP reference (kriswiner LSM6DSV_SFLP_Ladybug), which feeds sflpq={w,x,y,z} straight
// into the identical extractor formulas and gets correct, yaw-independent roll/pitch. Conjugating
// the quaternion inverts the rotation, and extracting ZYX Euler from an inverted rotation
// cross-couples roll with yaw (the inverse of a ZYX rotation is XYZ) — that was the coupling bug.
//
// The only transform applied is the fixed device-body -> aircraft-body mounting trim, right-
// multiplied on the body side. It is yaw-independent and cannot re-introduce coupling.
glm::quat SensorFusion::SflpToAircraftAttitude(const glm::quat& q_sflp) const {
  return glm::normalize(q_sflp * config_.body_mount);
}

void SensorFusion::SetGnss(bool valid, float ground_speed_mps, float track_deg) {
  const int64_t now_us = esp_timer_get_time();
  if (valid && (gnss_change_us_ == 0 || ground_speed_mps != ground_speed_mps_ || track_deg != gnss_track_deg_)) {
    gnss_change_us_ = now_us;  // a new fix
    gnss_fix_pending_ = true;
  }
  // Moving, but neither speed nor track has changed for gnss_stale_s: the data is stale.
  const bool stale = valid && ground_speed_mps > config_.bias_max_ground_speed_mps &&
                     (now_us - gnss_change_us_) * 1e-6f > config_.gnss_stale_s;
  if (!valid || stale) {
    gnss_valid_ = false;
    along_track_accel_mps2_ = 0.f;
    speed_window_start_us_ = 0;
    if (!valid) gnss_change_us_ = 0;
    return;
  }
  if (config_.gnss_dv_enabled && config_.gnss_dv_along_track) {
    // along_track_accel_mps2_ comes from the GNSS dV reference (GnssDvReference).
  } else if (speed_window_start_us_ == 0) {
    along_track_accel_mps2_ = 0.f;
    speed_window_start_us_ = now_us;
    speed_window_start_mps_ = ground_speed_mps;
  } else {
    const float window_s = (now_us - speed_window_start_us_) * 1e-6f;
    if (window_s >= config_.gnss_accel_window_s) {
      along_track_accel_mps2_ =
          std::clamp((ground_speed_mps - speed_window_start_mps_) / window_s, -0.5f * kGravityMps2,
                     0.5f * kGravityMps2);
      speed_window_start_us_ = now_us;
      speed_window_start_mps_ = ground_speed_mps;
    }
  }
  gnss_valid_ = true;
  ground_speed_mps_ = ground_speed_mps;
  gnss_track_deg_ = track_deg;
}

bool SensorFusion::LoadGyroBias(glm::vec3* bias_dps) {
  nvs_handle_t h;
  if (nvs_open(kNvsNamespace, NVS_READONLY, &h) != ESP_OK) return false;
  GyroBiasRecord r;
  size_t len = sizeof(r);
  const bool ok = nvs_get_blob(h, kNvsGyroBiasKey, &r, &len) == ESP_OK && len == sizeof(r) &&
                  r.magic == kNvsGyroBiasMagic;
  nvs_close(h);
  if (!ok) return false;
  for (int k = 0; k < 3; k++) {
    if (!(fabsf(r.bias_dps[k]) < 10.f)) return false;  // also rejects NaN
  }
  *bias_dps = glm::vec3(r.bias_dps[0], r.bias_dps[1], r.bias_dps[2]);
  return true;
}

void SensorFusion::SaveGyroBias(const glm::vec3& bias_dps, int64_t now_us) {
  bias_saved_dps_ = bias_dps;  // also on failure: don't retry every sample
  bias_saved_ = true;
  bias_saved_us_ = now_us;
  nvs_handle_t h;
  if (nvs_open(kNvsNamespace, NVS_READWRITE, &h) != ESP_OK) return;
  const GyroBiasRecord r = {kNvsGyroBiasMagic, {bias_dps.x, bias_dps.y, bias_dps.z}};
  if (nvs_set_blob(h, kNvsGyroBiasKey, &r, sizeof(r)) == ESP_OK && nvs_commit(h) == ESP_OK) {
    ahrs_status_.gyro_bias_saves++;
    ESP_LOGI(kTag, "Gyro bias saved (%.3f, %.3f, %.3f) dps", bias_dps.x, bias_dps.y, bias_dps.z);
  }
  nvs_close(h);
}

void SensorFusion::PushHistory(int64_t now_us) {
  // Gyro heading of the nose (CW from the AHRS's arbitrary north), unwrapped. Held while the nose is near vertical.
  const FusionQuaternion qf = FusionAhrsGetQuaternion(&ahrs_);
  const glm::vec3 nose_w = glm::quat(qf.element.w, qf.element.x, qf.element.y, qf.element.z) * nose_sensor_;
  if (nose_w.x * nose_w.x + nose_w.y * nose_w.y > 0.1f) {
    const float h = atan2f(-nose_w.y, nose_w.x) * kRad2Deg;  // NWU: east = -y
    gyro_heading_deg_ += Wrap180(h - gyro_heading_deg_);
  }
  if (history_head_ < 0 || now_us - history_[history_head_].t_us >= kHistoryBinUs) {
    history_head_ = (history_head_ + 1) % kHistoryBins;
    history_[history_head_] = HistoryBin{};
    history_[history_head_].t_us = now_us;
  }
  HistoryBin& h = history_[history_head_];
  h.heading_deg = gyro_heading_deg_;
  h.force_sum_g += pending_force_sum_g_;
  h.nose_sum += pending_nose_sum_;
  h.n += pending_n_;
  pending_force_sum_g_ = pending_nose_sum_ = glm::vec3(0.f);
  pending_n_ = 0;
}

const SensorFusion::HistoryBin* SensorFusion::HistoryAt(int64_t t_us) const {
  if (history_head_ < 0) return nullptr;
  for (int k = 0; k < kHistoryBins; k++) {
    const HistoryBin& b = history_[(history_head_ - k + kHistoryBins) % kHistoryBins];
    if (b.t_us == 0) return nullptr;
    if (b.t_us <= t_us) return &b;
  }
  return nullptr;  // older than the history
}

// Wind from two GNSS velocities and nose directions, ported from ArduPilot's AP_AHRS_Backend::estimate_wind()
// (libraries/AP_AHRS/AP_AHRS_DCM.cpp, commit 20ed3118; "based on the wind speed estimation code from MatrixPilot by
// Bill Premerlani. Adaption for ArduPilot by Jon Challinger", http://gentlenav.googlecode.com/files/WindEstimation.pdf).
// ArduPilot is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
// License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any
// later version. Changes: horizontal only (2-D GNSS velocity, unit horizontal nose direction from the gyro heading,
// whose arbitrary north the rotation angle theta absorbs); running mean for the first samples, then ArduPilot's
// 0.05 blend; airspeed sanity checks.
void SensorFusion::EstimateWind(const glm::vec2& vel_ne, float nose_heading_deg, int64_t now_us) {
  const glm::vec2 fuse(cosf(nose_heading_deg * kDeg2Rad), sinf(nose_heading_deg * kDeg2Rad));
  // Scrap the data and start over if a direction change takes too long.
  if (!wind_have_last_ || (now_us - wind_last_us_) * 1e-6f > config_.wind_pair_timeout_s) {
    wind_have_last_ = true;
    wind_last_us_ = now_us;
    wind_last_fuse_ = fuse;
    wind_last_vel_ = vel_ne;
    return;
  }
  const glm::vec2 fuse_diff = fuse - wind_last_fuse_;
  const float diff_length = glm::length(fuse_diff);
  if (diff_length <= config_.wind_min_turn) return;
  // When turning, use the attitude response to estimate the wind speed.
  const glm::vec2 vel_diff = vel_ne - wind_last_vel_;
  const float V = glm::length(vel_diff) / diff_length;  // airspeed, equation 6
  const glm::vec2 fuse_sum = fuse + wind_last_fuse_;
  const glm::vec2 vel_sum = vel_ne + wind_last_vel_;
  wind_last_fuse_ = fuse;
  wind_last_vel_ = vel_ne;
  wind_last_us_ = now_us;
  const float theta = atan2f(vel_diff.y, vel_diff.x) - atan2f(fuse_diff.y, fuse_diff.x);
  const float sintheta = sinf(theta), costheta = cosf(theta);
  const glm::vec2 wind = 0.5f * glm::vec2(vel_sum.x - V * (costheta * fuse_sum.x - sintheta * fuse_sum.y),
                                          vel_sum.y - V * (sintheta * fuse_sum.x + costheta * fuse_sum.y));
  if (V < config_.wind_min_speed_mps || glm::length(wind) > config_.wind_max_mps) return;
  if (wind_samples_ > 0 && glm::length(wind) >= glm::length(wind_ne_) + 20.f) return;  // ArduPilot's spike check
  wind_samples_++;
  const float gain = std::max(config_.wind_gain, 1.f / wind_samples_);
  wind_ne_ += gain * (wind - wind_ne_);
  wind_sample_us_ = now_us;
}

// The DCM GNSS velocity reference (ArduPilot AP_AHRS_DCM::drift_correction(), GPL-3.0-or-later, commit 20ed3118:
// GA_e = normalize(-g + dV / (T g)) against the delayed integral of the earth-frame specific force, ra_delayed()).
void SensorFusion::GnssDvReference(const glm::vec2& vel_ne, int64_t now_us) {
  const bool have_prev = gnss_prev_fix_;
  const glm::vec2 prev_vel = gnss_prev_vel_ne_;
  const int64_t prev_us = gnss_prev_fix_us_;
  gnss_prev_fix_ = true;
  gnss_prev_vel_ne_ = vel_ne;
  gnss_prev_fix_us_ = now_us;
  if (!have_prev) return;
  const float T = (now_us - prev_us) * 1e-6f;
  if (T < 0.5f || T > 3.f) return;
  // GNSS acceleration along / across the air heading (the nose; ground velocity - wind).
  const glm::vec2 acc_ne = (vel_ne - prev_vel) / T;
  glm::vec2 air = 0.5f * (vel_ne + prev_vel);
  if (wind_valid_ && ground_speed_mps_ > config_.wind_min_speed_mps) air -= wind_ne_;
  float along = 0.f, right = 0.f;  // at rest: gravity only
  if (glm::length(air) > 1.f) {
    const glm::vec2 u = glm::normalize(air);
    along = glm::dot(acc_ne, u);
    right = glm::dot(acc_ne, glm::vec2(-u.y, u.x));
  }
  // The along-heading part is also the along-track term of the kinematic acceleration: one fix interval old,
  // rather than the speed change over gnss_accel_window_s, and wind-free.
  if (config_.gnss_dv_along_track) {
    along_track_accel_mps2_ = std::clamp(along, -0.5f * kGravityMps2, 0.5f * kGravityMps2);
  }
  // IMU side over the same interval, delayed by the GNSS latency.
  const int64_t lat_us = static_cast<int64_t>(config_.gnss_latency_s * 1e6f);
  const int64_t t0 = prev_us - lat_us, t1 = now_us - lat_us;
  glm::vec3 force(0.f), nose(0.f);
  uint32_t n = 0;
  int64_t covered_from = t1;
  for (int k = 0; k < kHistoryBins; k++) {
    const HistoryBin& b = history_[(history_head_ - k + kHistoryBins) % kHistoryBins];
    if (b.t_us == 0 || b.t_us < t0) break;
    if (b.t_us >= t1) continue;
    force += b.force_sum_g;
    nose += b.nose_sum;
    n += b.n;
    covered_from = b.t_us;
  }
  if (n == 0 || (covered_from - t0) > kHistoryBinUs + 50000 || glm::length(glm::vec2(nose)) < 0.1f * n) return;
  force /= static_cast<float>(n);
  const glm::vec3 fwd_w = glm::normalize(glm::vec3(nose.x, nose.y, 0.f));
  const glm::vec3 right_w = glm::cross(fwd_w, glm::vec3(0.f, 0.f, 1.f));
  const glm::vec3 ref = glm::normalize(glm::vec3(0.f, 0.f, 1.f) + (along * fwd_w + right * right_w) / kGravityMps2);
  const glm::vec3 meas = glm::normalize(force);
  const glm::vec3 err = glm::cross(meas, ref);  // world-frame rotation (sine) taking the estimate to the reference
  const float err_deg = asinf(std::min(glm::length(err), 1.f)) * kRad2Deg;
  ahrs_status_.gnss_dv_error_deg = err_deg;
  if (err_deg > config_.gnss_dv_max_error_deg) return;
  dv_error_w_ = glm::vec3(err.x, err.y, 0.f);  // tilt only: the vertical is the heading, unobservable here
  dv_until_us_ = now_us + static_cast<int64_t>(config_.gnss_dv_hold_s * 1e6f);
  ahrs_status_.gnss_dv_updates++;
}

void SensorFusion::AddBiasCorrection(const glm::vec3& d_dps, float dt) {
  const float slew = config_.bias_i_slew_dps_per_min / 60.f * dt;
  for (int k = 0; k < 3; k++) {
    omega_i_dps_[k] = std::clamp(omega_i_dps_[k] + std::clamp(d_dps[k], -slew, slew), -config_.bias_i_max_dps,
                                 config_.bias_i_max_dps);
  }
}

// Vertical-axis bias from the GNSS track rate in straight flight: track change over the fix interval against the
// gyro (nose) heading change over the same interval, delayed by the GNSS latency.
void SensorFusion::TrackRateBias(int64_t now_us) {
  const bool have_prev = yaw_prev_fix_;
  const float prev_track = yaw_prev_track_deg_;
  const int64_t prev_us = yaw_prev_us_;
  yaw_prev_fix_ = true;
  yaw_prev_track_deg_ = gnss_track_deg_;
  yaw_prev_us_ = now_us;
  const float T = (now_us - prev_us) * 1e-6f;
  if (!have_prev || T < 0.5f || T > 3.f || ground_speed_mps_ < config_.wind_min_speed_mps) return;
  const int64_t lat_us = static_cast<int64_t>(config_.gnss_latency_s * 1e6f);
  const HistoryBin* b0 = HistoryAt(prev_us - lat_us);
  const HistoryBin* b1 = HistoryAt(now_us - lat_us);
  if (b0 == nullptr || b1 == nullptr) return;
  const float track_rate = Wrap180(gnss_track_deg_ - prev_track) / T;
  const float gyro_rate = (b1->heading_deg - b0->heading_deg) / T;  // deg/s CW
  if (fabsf(track_rate) > config_.bias_i_max_turn_dps ||
      fabsf(turn_rate_lpf_rps_) * kRad2Deg > config_.bias_i_max_turn_dps) {
    return;
  }
  // The gyro heading turns CW at b too fast: add b about "up" (CCW), i.e. along the sensor-frame up vector.
  const FusionVector up_f = FusionAhrsGetGravity(&ahrs_);
  const glm::vec3 up(up_f.axis.x, up_f.axis.y, up_f.axis.z);
  AddBiasCorrection(config_.bias_i_yaw_gain * (gyro_rate - track_rate) * up, T);
}

void SensorFusion::ProcessGnssFix(int64_t now_us) {
  gnss_fix_pending_ = false;
  // A bias learned without GNSS is discarded if the GNSS then shows we are flying: it was learned in flight.
  if (gnss_valid_ && bias_provisional_ && ground_speed_mps_ > config_.bias_airborne_speed_mps) {
    FusionBiasSetOffset(&bias_, FusionVector{.axis = {bias_reference_dps_.x, bias_reference_dps_.y,
                                                      bias_reference_dps_.z}});
    bias_provisional_ = false;
    ESP_LOGW(kTag, "Gyro bias learned without GNSS while flying: reverted to (%.3f, %.3f, %.3f) dps",
             bias_reference_dps_.x, bias_reference_dps_.y, bias_reference_dps_.z);
  }
  if (!gnss_valid_) {
    gnss_prev_fix_ = false;
    yaw_prev_fix_ = false;
    return;
  }
  // (with gnss_dv_along_track, the along-track term must not outlive a lost fix: SetGnss() zeroes it.)
  const glm::vec2 vel_ne = ground_speed_mps_ * glm::vec2(cosf(gnss_track_deg_ * kDeg2Rad),
                                                         sinf(gnss_track_deg_ * kDeg2Rad));
  if (config_.gnss_dv_enabled) GnssDvReference(vel_ne, now_us);
  TrackRateBias(now_us);
  if (ground_speed_mps_ < config_.track_heading_min_speed_mps) return;
  const HistoryBin* b = HistoryAt(now_us - static_cast<int64_t>(config_.gnss_latency_s * 1e6f));
  if (b == nullptr) return;
  // Wind, and the airspeed for the centripetal term (the ground speed until the wind is known).
  if (config_.wind_enabled && ground_speed_mps_ > config_.wind_min_speed_mps) {
    EstimateWind(vel_ne, b->heading_deg, now_us);
  }
  wind_valid_ = wind_samples_ >= config_.wind_valid_samples &&
                (now_us - wind_sample_us_) * 1e-6f < config_.wind_timeout_s;
  airspeed_mps_ = wind_valid_ ? glm::length(vel_ne - wind_ne_) : ground_speed_mps_;
  // 0x4C heading: slave the gyro heading at the fix time to the track (Stratux's AHRSGyroHeading).
  const float offset = Wrap180(gnss_track_deg_ - b->heading_deg);
  if (!track_offset_init_ || fabsf(Wrap180(offset - track_offset_deg_)) > 30.f) {
    track_offset_deg_ = offset;
    track_offset_init_ = true;
  } else {
    track_offset_deg_ = Wrap180(track_offset_deg_ + config_.track_heading_gain * Wrap180(offset - track_offset_deg_));
  }
}

bool SensorFusion::UpdateAhrs(const glm::quat& q_sflp_raw, int64_t now_us) {
  if (!ahrs_configured_) {
    const float rate_hz = imu_.GetFifoSampleRateHz();
    if (rate_hz <= 0.f) return false;  // IMU not up (or FIFO batching off)
    FusionAhrsInitialise(&ahrs_);
    FusionAhrsSettings settings = fusionAhrsDefaultSettings;
    settings.sampleRate = rate_hz;
    settings.convention = FusionConventionNwu;  // Z-up world, like the SFLP game rotation vector
    settings.gain = config_.ahrs_gain;
    settings.gyroscopeRange = config_.ahrs_gyro_range_dps;
    settings.accelerationRejection = config_.ahrs_accel_rejection_deg;
    settings.magneticRejection = 0.f;
    settings.rejectionTimeout = config_.ahrs_rejection_timeout_s;
    FusionAhrsSetSettings(&ahrs_, &settings);
    FusionBiasInitialise(&bias_);
    FusionBiasSettings bias_settings = fusionBiasDefaultSettings;
    bias_settings.sampleRate = rate_hz;
    FusionBiasSetSettings(&bias_, &bias_settings);
    nose_sensor_ = glm::normalize(config_.body_mount * config_.nose_aircraft);
    // SflpToAircraftAttitude's aircraft frame is X aft, Y right, Z up.
    right_sensor_ = glm::normalize(config_.body_mount * glm::vec3(0.f, 1.f, 0.f));
    up_body_sensor_ = glm::normalize(config_.body_mount * glm::vec3(0.f, 0.f, 1.f));
    glm::vec3 stored_bias;
    if (LoadGyroBias(&stored_bias)) {
      FusionBiasSetOffset(&bias_, FusionVector{.axis = {stored_bias.x, stored_bias.y, stored_bias.z}});
      bias_reference_dps_ = bias_saved_dps_ = stored_bias;
      bias_confirmed_ = bias_saved_ = true;
      ESP_LOGI(kTag, "Gyro bias restored (%.3f, %.3f, %.3f) dps", stored_bias.x, stored_bias.y, stored_bias.z);
    }
    ahrs_status_.sample_rate_hz = rate_hz;
    ahrs_configured_ = true;
  }

  // Kinematic acceleration of flying along the nose at the airspeed (zero without GNSS).
  if (!gnss_valid_ || ground_speed_mps_ < config_.wind_min_speed_mps) airspeed_mps_ = ground_speed_mps_;
  const float v = gnss_valid_ ? airspeed_mps_ : 0.f;
  const float v_dot_gnss = gnss_valid_ ? along_track_accel_mps2_ : 0.f;
  const float dt = 1.f / ahrs_status_.sample_rate_hz;
  const float accel_alpha = 1.f - expf(-2.f * kPi * config_.accel_lpf_hz * dt);
  const float turn_alpha = 1.f - expf(-dt / config_.turn_rate_tau_s);
  const float rest_alpha = 1.f - expf(-dt / config_.rest_filter_tau_s);
  const float out_alpha = 1.f - expf(-dt / config_.output_tau_s);
  const float match_alpha = config_.accel_match_tau_s > 0.f ? 1.f - expf(-dt / config_.accel_match_tau_s) : 1.f;
  const bool gnss_slow = gnss_valid_ && ground_speed_mps_ < config_.bias_max_ground_speed_mps;
  const bool dv_correct = gnss_valid_ && now_us < dv_until_us_ && !FusionAhrsGetFlags(&ahrs_).startup;

  Lsm6dsv::FifoSample samples[kFifoBatch];
  size_t n = 0;
  for (int batch = 0; batch < 64; batch++) {  // the FIFO holds at most 256 samples
    bool overrun = false;
    n = imu_.ReadFifo(samples, kFifoBatch, &overrun);
    if (overrun) ahrs_status_.fifo_overruns++;
    for (size_t i = 0; i < n; i++) {
      const glm::vec3 g_dps = samples[i].gyro_mdps * 1e-3f;
      const glm::vec3 a_raw = samples[i].accel_mg * 1e-3f;
      const bool first = accel_lpf_g_ == glm::vec3(0.f);
      accel_lpf_g_ = first ? a_raw : accel_lpf_g_ + accel_alpha * (a_raw - accel_lpf_g_);
      gyro_lpf_dps_ = first ? g_dps : gyro_lpf_dps_ + accel_alpha * (g_dps - gyro_lpf_dps_);
      // Rest detection (VQF + ArduPilot EKF3, see Config).
      if (first) rest_lp_accel_g_ = accel_lpf_g_, rest_lp_gyro_dps_ = gyro_lpf_dps_;
      rest_lp_accel_g_ += rest_alpha * (accel_lpf_g_ - rest_lp_accel_g_);
      rest_lp_gyro_dps_ += rest_alpha * (gyro_lpf_dps_ - rest_lp_gyro_dps_);
      const FusionVector offset = FusionBiasGetOffset(&bias_);
      const glm::vec3 rate_dps = rest_lp_gyro_dps_ - glm::vec3(offset.axis.x, offset.axis.y, offset.axis.z);
      const bool still =
          glm::length(gyro_lpf_dps_ - rest_lp_gyro_dps_) < config_.rest_gyro_th_dps &&
          glm::length(accel_lpf_g_ - rest_lp_accel_g_) < config_.rest_accel_th_g &&
          fabsf(glm::length(accel_lpf_g_) - 1.f) < config_.rest_accel_norm_th_g &&
          fabsf(rate_dps.x) < config_.rest_gyro_th_dps && fabsf(rate_dps.y) < config_.rest_gyro_th_dps &&
          fabsf(rate_dps.z) < config_.rest_gyro_th_dps;
      rest_time_s_ = still ? rest_time_s_ + dt : 0.f;
      const bool at_rest = rest_time_s_ >= config_.rest_min_s;
      const bool learn_bias = at_rest && (gnss_slow || !gnss_valid_);
      FusionVector gyro = {.axis = {g_dps.x, g_dps.y, g_dps.z}};
      gyro = learn_bias ? FusionBiasUpdate(&bias_, gyro) : FusionVectorSubtract(gyro, offset);
      // In-flight bias integrator: handed back to FusionBias at rest (decays over 10 s), applied otherwise.
      if (learn_bias) omega_i_dps_ *= 1.f - dt / 10.f;
      gyro = FusionVectorAdd(gyro, FusionVector{.axis = {omega_i_dps_.x, omega_i_dps_.y, omega_i_dps_.z}});
      const FusionQuaternion qs = FusionAhrsGetQuaternion(&ahrs_);
      const glm::quat q_s(qs.element.w, qs.element.x, qs.element.y, qs.element.z);  // sensor -> world
      // GNSS dV tilt reference correction (DCM omega_P), in the sensor frame, deg/s.
      glm::vec3 omega_corr_dps(0.f);
      if (dv_correct) omega_corr_dps = (config_.gnss_dv_gain * kRad2Deg) * (glm::inverse(q_s) * dv_error_w_);
      // World-frame specific force and horizontal nose for the GNSS dV reference.
      pending_force_sum_g_ += q_s * a_raw;
      const glm::vec3 nose_w = q_s * nose_sensor_;
      pending_nose_sum_ += glm::vec3(nose_w.x, nose_w.y, 0.f);
      pending_n_++;
      if (learn_bias && !gnss_valid_) {
        bias_provisional_ = true;
        if (bias_confirmed_) {
          const glm::vec3 lo = bias_reference_dps_ - config_.bias_provisional_max_dps;
          const glm::vec3 hi = bias_reference_dps_ + config_.bias_provisional_max_dps;
          FusionVector b = FusionBiasGetOffset(&bias_);
          for (int k = 0; k < 3; k++) b.array[k] = std::clamp(b.array[k], lo[k], hi[k]);
          FusionBiasSetOffset(&bias_, b);
        }
      }
      confirmed_rest_s_ = (learn_bias && gnss_slow) ? confirmed_rest_s_ + dt : 0.f;
      if (confirmed_rest_s_ > config_.rest_min_s) {  // confirmed by the GNSS
        const FusionVector b = FusionBiasGetOffset(&bias_);
        bias_reference_dps_ = glm::vec3(b.axis.x, b.axis.y, b.axis.z);
        bias_provisional_ = false;
        bias_confirmed_ = true;
        if (confirmed_rest_s_ > config_.bias_save_rest_s &&
            (!bias_saved_ || (now_us - bias_saved_us_) * 1e-6f > config_.bias_save_interval_s)) {
          const glm::vec3 d = bias_reference_dps_ - bias_saved_dps_;
          if (!bias_saved_ || fmaxf(fabsf(d.x), fmaxf(fabsf(d.y), fabsf(d.z))) > config_.bias_save_min_change_dps) {
            SaveGyroBias(bias_reference_dps_, now_us);
          } else {
            bias_saved_us_ = now_us;  // unchanged: check again after the interval
          }
        }
      }
      ahrs_status_.at_rest = at_rest;
      // Accelerometer = specific force = a - g. Remove the kinematic acceleration a (sensor frame) so that the
      // correction only sees gravity: V * turn rate towards the inside of the turn, horizontal and square to
      // the nose, plus the along-track acceleration when flying straight.
      const FusionVector up_f = FusionAhrsGetGravity(&ahrs_);  // unit "up" in the sensor frame
      const glm::vec3 up(up_f.axis.x, up_f.axis.y, up_f.axis.z);
      const glm::vec3 omega(gyro.axis.x * kDeg2Rad, gyro.axis.y * kDeg2Rad, gyro.axis.z * kDeg2Rad);
      // Turn rate of the flight path: the rate about the vertical, without the roll rate about the nose (with
      // the nose a few degrees above the horizon a 15 deg/s roll-in would otherwise read as a ~1 deg/s turn).
      // For a rotation W about the vertical, (w - (w.n)n).up = W (1 - (n.up)^2), hence the division.
      const float nose_up = glm::dot(nose_sensor_, up);
      const float turn_rate_rps = glm::dot(omega - glm::dot(omega, nose_sensor_) * nose_sensor_, up) /
                                  std::max(1.f - nose_up * nose_up, 0.25f);
      turn_rate_lpf_rps_ += turn_alpha * (turn_rate_rps - turn_rate_lpf_rps_);
      glm::vec3 a_kin(0.f);
      const glm::vec3 nose_h = nose_sensor_ - glm::dot(nose_sensor_, up) * up;
      if (v > 0.f && glm::length(nose_h) > 0.1f) {
        const glm::vec3 fwd = glm::normalize(nose_h);
        const bool straight = fabsf(turn_rate_lpf_rps_) < config_.along_track_max_turn_dps * kDeg2Rad;
        a_kin = v * turn_rate_rps * glm::cross(up, fwd) + (straight ? v_dot_gnss : 0.f) * fwd;
      }
      // The measured and the predicted acceleration go through the SAME filters (item 3 of the t-0273 gap
      // analysis). Before, the accelerometer had 2 Hz and the turn rate a 1 s low-pass, so at roll-in the
      // accelerometer saw the centripetal force ~1 s before it was removed. Now their difference is low-passed
      // at accel_lpf_hz (vibration) in the sensor frame, and its lateral component (horizontal, square to the
      // nose: where turbulence wobble x V lands) is smoothed over accel_match_tau_s in the world frame, so it
      // doesn't delay the attitude (as VQF filters in its quasi-inertial frame). Along the nose and vertically
      // it stays fast, so that a sudden error (e.g. the take-off roll before the GNSS shows it) is still
      // rejected by Fusion's 10 deg gate rather than eased in under it.
      const glm::vec3 resid = a_raw - a_kin / kGravityMps2;
      resid_lpf_g_ = first ? resid : resid_lpf_g_ + accel_alpha * (resid - resid_lpf_g_);
      glm::vec3 a_g = resid_lpf_g_;
      const glm::vec3 lat_s = glm::cross(up, nose_h);  // lateral (left), sensor frame
      if (glm::length(lat_s) > 0.1f) {
        const FusionQuaternion qf = FusionAhrsGetQuaternion(&ahrs_);
        const glm::quat q(qf.element.w, qf.element.x, qf.element.y, qf.element.z);
        const glm::vec3 lat_w = glm::normalize(q * lat_s);  // horizontal in the world frame
        const float lat = glm::dot(q * resid_lpf_g_, lat_w);
        // The smoothed lateral component is kept as a world-frame vector (it turns with a turning aircraft).
        lat_world_g_ = (match_reset_ || FusionAhrsGetFlags(&ahrs_).startup)
                           ? lat * lat_w
                           : lat_world_g_ + match_alpha * (lat * lat_w - lat_world_g_);
        match_reset_ = false;
        a_g += glm::inverse(q) * ((glm::dot(lat_world_g_, lat_w) - lat) * lat_w);
      }
      // In-flight bias integrator, tilt axes: the inclination residual Fusion corrects (its feedback direction,
      // accelerometer x estimated up), integrated in straight GNSS-compensated flight only.
      const FusionAhrsFlags fl = FusionAhrsGetFlags(&ahrs_);
      const float g_norm = glm::length(a_g);
      if (gnss_valid_ && !learn_bias && ground_speed_mps_ > config_.wind_min_speed_mps && g_norm > 0.5f &&
          fabsf(turn_rate_lpf_rps_) * kRad2Deg < config_.bias_i_max_turn_dps &&
          glm::length(omega) * kRad2Deg < config_.bias_i_spin_limit_dps && !fl.startup &&
          !fl.accelerationRecovery && !FusionAhrsGetInternalStates(&ahrs_).accelerometerIgnored) {
        const glm::vec3 e = glm::cross(a_g / g_norm, up);  // rad (sine)
        AddBiasCorrection((config_.bias_i_gain * kRad2Deg * dt) * e, dt);
      }
      // Stratux 0x4C extras from the vibration-filtered accelerometer and the gyro turn rate.
      const float f_right = glm::dot(accel_lpf_g_, right_sensor_), f_up = glm::dot(accel_lpf_g_, up_body_sensor_);
      slip_skid_deg_ += out_alpha * (atan2f(f_right, f_up) * kRad2Deg - slip_skid_deg_);
      turn_rate_out_dps_ += out_alpha * (-turn_rate_rps * kRad2Deg - turn_rate_out_dps_);
      g_load_ += out_alpha * (f_up - g_load_);
      const FusionVector gyro_corr = {.axis = {gyro.axis.x + omega_corr_dps.x, gyro.axis.y + omega_corr_dps.y,
                                               gyro.axis.z + omega_corr_dps.z}};
      FusionAhrsUpdateNoMagnetometer(&ahrs_, gyro_corr, FusionVector{.axis = {a_g.x, a_g.y, a_g.z}});
    }
    ahrs_status_.samples += n;
    if (n > 0) last_fifo_sample_us_ = now_us;
    if (n < kFifoBatch) break;
  }
  PushHistory(now_us);
  if (gnss_fix_pending_) ProcessGnssFix(now_us);

  const FusionAhrsFlags flags = FusionAhrsGetFlags(&ahrs_);
  const FusionAhrsInternalStates states = FusionAhrsGetInternalStates(&ahrs_);
  const FusionVector bias = FusionBiasGetOffset(&bias_);
  ahrs_status_.accel_error_deg = states.accelerationError;
  ahrs_status_.accel_ignored = states.accelerometerIgnored;
  ahrs_status_.accel_recovery = flags.accelerationRecovery;
  ahrs_status_.gnss_valid = gnss_valid_;
  ahrs_status_.gnss_fresh = gnss_valid_;
  ahrs_status_.ground_speed_mps = gnss_valid_ ? ground_speed_mps_ : 0.f;
  ahrs_status_.along_track_accel_mps2 = v_dot_gnss;
  ahrs_status_.gyro_bias_dps = glm::vec3(bias.axis.x, bias.axis.y, bias.axis.z);
  ahrs_status_.gyro_bias_confirmed = bias_confirmed_ && !bias_provisional_;
  ahrs_status_.wind_valid = wind_valid_;
  ahrs_status_.omega_i_dps = omega_i_dps_;
  ahrs_status_.wind_n_mps = wind_ne_.x;
  ahrs_status_.wind_e_mps = wind_ne_.y;
  ahrs_status_.airspeed_mps = v;
  const FusionVector up = FusionAhrsGetGravity(&ahrs_);
  ahrs_status_.up_sensor = glm::vec3(up.axis.x, up.axis.y, up.axis.z);
  const glm::vec3 up_sflp = glm::inverse(q_sflp_raw) * glm::vec3(0.f, 0.f, 1.f);
  ahrs_status_.sflp_tilt_diff_deg =
      acosf(std::clamp(glm::dot(ahrs_status_.up_sensor, up_sflp), -1.f, 1.f)) * kRad2Deg;

  const bool fresh = last_fifo_sample_us_ != 0 &&
                     (now_us - last_fifo_sample_us_) * 1e-6f < config_.ahrs_sflp_fallback_s;
  if (!fresh || flags.startup) return false;  // Fusion converges from the accelerometer for 3 s after boot
  if (!ahrs_heading_aligned_) {
    // Start from the SFLP's (arbitrary) yaw so the heading doesn't jump when the AHRS takes over.
    FusionAhrsSetHeading(&ahrs_, QuatYaw(q_sflp_raw) * kRad2Deg);
    ahrs_heading_aligned_ = true;
    match_reset_ = true;  // the world frame turned
    history_head_ = -1;  // the gyro heading jumped
    for (HistoryBin& b : history_) b.t_us = 0;
    track_offset_init_ = false;
  }
  return true;
}

void SensorFusion::ResetRateStats() {
  ahrs_status_.updates = ahrs_status_.updates_with_samples = 0;
  ahrs_status_.gap_max_us = ahrs_status_.batch_max = 0;
  for (int i = 0; i < 3; i++) ahrs_status_.invalid_ms[i] = ahrs_status_.invalid_arms[i] = 0;
  ahrs_status_.stats_samples0 = ahrs_status_.samples;
  ahrs_status_.stats_t0_us = esp_timer_get_time();
}

void SensorFusion::Update() {
  // 1. Drive the magnetometer state machine (alternating mag/temp single-shots).
  mag_.Update();

  // Read the sensors. The IMU quaternion is refreshed asynchronously by the IMU's
  // INT2 reader task; we only read it here.
  glm::quat q_imu        = imu_.GetQuaternion();
  const glm::quat q_sflp_raw = q_imu;  // Raw SFLP game rotation vector, before any conjugation.
  const bool imu_valid   = imu_.IsQuaternionValid();
  const glm::vec3 mag_raw = mag_.GetMagneticFieldGauss();

  // Self-timed dt.
  const int64_t now_us = esp_timer_get_time();
  float dt = config_.default_dt_sec;
  if (last_update_us_ != 0) {
    const float measured = (now_us - last_update_us_) * 1e-6f;
    if (measured > 0.0f) dt = measured;
    const uint32_t gap = static_cast<uint32_t>(now_us - last_update_us_);
    if (gap > ahrs_status_.gap_max_us) ahrs_status_.gap_max_us = gap;
  }
  ahrs_status_.updates++;
  if (ahrs_status_.stats_t0_us == 0) ahrs_status_.stats_t0_us = now_us;
  const uint32_t samples_before = ahrs_status_.samples;
  last_update_us_ = now_us;

  // ESP32 AHRS on the IMU FIFO samples (drained every call, also while the SFLP isn't valid yet).
  const bool ahrs_ok = config_.ahrs_enabled && UpdateAhrs(q_sflp_raw, now_us);
  ahrs_status_.active = ahrs_ok;
  const uint32_t sflp_count = imu_.GetQuaternionCount();
  if (sflp_count != sflp_count_) {
    sflp_count_ = sflp_count;
    sflp_sample_us_ = now_us;
  }
  fused_sample_us_ = ahrs_ok ? last_fifo_sample_us_ : sflp_sample_us_;
  const uint32_t batch = ahrs_status_.samples - samples_before;
  if (batch > 0) ahrs_status_.updates_with_samples++;
  if (batch > ahrs_status_.batch_max) ahrs_status_.batch_max = batch;
  ahrs_status_.update_us = static_cast<float>(esp_timer_get_time() - now_us);

  // Output validity. Without GNSS compensation a sustained turn is levelled by the accelerometer correction, and
  // in acceleration recovery Fusion trusts an accelerometer it disagrees with: invalid then, and while it
  // re-levels after.
  if (ahrs_ok) {
    const float turn_dps = turn_rate_lpf_rps_ * kRad2Deg;
    UnaidedTurnGate::Params gp;
    gp.rate_dps = config_.unaided_turn_dps;
    gp.old_s = config_.unaided_turn_s;
    gp.heading_deg = config_.unaided_turn_heading_deg;
    gp.tau_s = config_.unaided_turn_tau_s;
    gp.one_way_s = config_.unaided_turn_one_way_s;
    turn_gate_.old_rule = !new_turn_gate_;
    const bool unaided = turn_gate_.Step(gp, turn_dps, gnss_valid_, dt);
    ahrs_status_.turn_heading_deg = turn_gate_.heading_deg;
    ahrs_status_.unaided_turn_s = turn_gate_.time_s;
    if (unaided || ahrs_status_.accel_recovery) {
      invalid_until_us_ = now_us + static_cast<int64_t>(config_.invalid_hold_s * 1e6f);
      ahrs_status_.invalid_reason = ahrs_status_.accel_recovery ? 2 : 1;
      ahrs_status_.invalid_arms[ahrs_status_.invalid_reason]++;
    }
    ahrs_status_.turn_lpf_dps = turn_dps;
    attitude_valid_ = now_us >= invalid_until_us_;
  } else {
    attitude_valid_ = true;  // SFLP fallback: as before
  }
  if (attitude_valid_) ahrs_status_.invalid_reason = 0;
  if (!attitude_valid_ && last_update_us_ != 0) ahrs_status_.invalid_ms[ahrs_status_.invalid_reason % 3] += (uint32_t)(dt * 1000.f);
  ahrs_status_.invalid_left_s = attitude_valid_ ? 0.f : (invalid_until_us_ - now_us) * 1e-6f;
  ahrs_status_.attitude_valid = attitude_valid_;
  track_offset_init_ = track_offset_init_ && ahrs_ok;
  track_heading_valid_ =
      ahrs_ok && track_offset_init_ && gnss_valid_ && ground_speed_mps_ >= config_.track_heading_min_speed_mps;
  track_heading_deg_ = Wrap360(gyro_heading_deg_ + track_offset_deg_);

  // 2. IMU gate: without a valid SFLP quaternion there is nothing to fuse.
  if (!imu_valid) {
    valid_         = false;
    heading_valid_ = false;
    fused_.quaternion = q_imu;  // harmless pass-through (identity until first INT2)
    return;
  }
  if (config_.imu_quat_conjugate) q_imu = glm::conjugate(q_imu);
  q_imu = glm::normalize(q_imu);

  // 3. Mag axis/sign remap into the IMU body frame.
  glm::vec3 m = RemapMag(mag_raw);

  // 4. Hard-iron auto-calibration: update running min/max on the remapped field.
  for (int k = 0; k < 3; ++k) {
    const float v = m[k];
    if (v < mag_min_[k]) mag_min_[k] = v;
    if (v > mag_max_[k]) mag_max_[k] = v;
    offset_[k] = 0.5f * (mag_min_[k] + mag_max_[k]);
  }
  const bool spans_ok =
      (mag_max_[0] - mag_min_[0]) > config_.min_span_gauss &&
      (mag_max_[1] - mag_min_[1]) > config_.min_span_gauss &&
      (mag_max_[2] - mag_min_[2]) > config_.min_span_gauss;
  calibrated_ = spans_ok;
  if (calibrated_ && !logged_calibrated_) {
    logged_calibrated_ = true;
    ESP_LOGI(kTag, "Mag calibration sufficient (spans x=%.2f y=%.2f z=%.2f G)",
             mag_max_[0] - mag_min_[0], mag_max_[1] - mag_min_[1],
             mag_max_[2] - mag_min_[2]);
  }

  // 5. Subtract hard-iron offset.
  m -= glm::vec3(offset_[0], offset_[1], offset_[2]);

  const float mag_norm = std::sqrt(m.x * m.x + m.y * m.y + m.z * m.z);
  const bool mag_usable = calibrated_ && (mag_norm > config_.min_mag_gauss);

  // 6. Tilt-compensated eCompass heading via full rotation: bring the body-frame field
  //    into the world frame with the gravity-referenced body->world quaternion, then
  //    take the horizontal heading. q_imu was conjugated above for the ATTITUDE output
  //    (imu_quat_conjugate); the eCompass needs the original gravity-referenced
  //    body->world orientation, so undo that conjugate here. (Confirmed from hardware:
  //    leveling with the attitude-output quaternion swings heading 80 deg under tilt;
  //    this form holds it to a few degrees.) yaw_imu uses the SAME quaternion so the
  //    IMU yaw cancels in `target`, preserving the drift-correction architecture.
  const glm::quat q_b2w = config_.imu_quat_conjugate ? glm::conjugate(q_imu) : q_imu;
  const glm::vec3 mw = q_b2w * m;

  // Signed eCompass heading (radians) used to steer the fused yaw.
  float mag_heading = config_.heading_sign * atan2f(mw.y, mw.x) +
                      config_.declination_deg * (kPi / 180.0f);
  mag_heading = WrapPi(mag_heading);

  // Mag-only debug headings (always computed, independent of mag_correction_enabled):
  // a phone-compass bearing (0..360, CW, North up). The tilt-compensated bearing uses
  // the leveled field (mw); the flat bearing uses the raw body-frame field (no IMU).
  mag_heading_valid_ = mag_usable;
  if (mag_usable) {
    mag_heading_level_deg_ = Wrap360(mag_heading * kRad2Deg);
    float flat = config_.heading_sign * atan2f(m.y, m.x) +
                 config_.declination_deg * (kPi / 180.0f);
    mag_heading_flat_deg_ = Wrap360(WrapPi(flat) * kRad2Deg);
  }

  if (config_.mag_correction_enabled && mag_usable) {
    // 7. Yaw error vs. the SFLP quaternion's current yaw, then complementary
    //    filter the world-Z yaw correction toward it.
    const float yaw_imu = QuatYaw(q_b2w);
    const float target  = WrapPi(mag_heading - yaw_imu);
    const float err     = WrapPi(target - yaw_offset_);

    float alpha = (config_.tau_sec > 0.0f) ? (dt / (config_.tau_sec + dt))
                                           : config_.mag_gain;
    alpha = std::clamp(alpha, 0.0f, 1.0f);
    yaw_offset_ = WrapPi(yaw_offset_ + alpha * err);
    heading_valid_ = true;
  } else {
    // Hold yaw_offset_; output carries the (uncorrected) SFLP yaw.
    heading_valid_ = false;
  }

  // 8. Fused attitude quaternion. The raw SFLP game rotation vector is already a body->world
  // attitude quaternion; feed it straight to the extractors (see SflpToAircraftAttitude), applying
  // only the fixed device->aircraft mounting trim. This is consumed by the GDL90 AHRS message and
  // the orientation cube.
  //
  // PATH A: the magnetometer yaw correction is currently disabled (mag_correction_enabled=false),
  // so yaw_offset_ is 0 and the drift-corrected quaternion is not applied here. When the mag path
  // is re-enabled it must steer yaw about the vertical; that reconciliation is a later pass.
  //
  // The attitude comes from the ESP32 AHRS when it is running (same conventions as the SFLP quaternion),
  // else from the SFLP.
  const glm::quat q_sflp_aircraft = SflpToAircraftAttitude(q_sflp_raw);
  sflp_roll_deg_ = QuatRoll(q_sflp_aircraft) * kRad2Deg;
  sflp_pitch_deg_ = QuatPitch(q_sflp_aircraft) * kRad2Deg;
  if (ahrs_ok) {
    const FusionQuaternion q = FusionAhrsGetQuaternion(&ahrs_);
    fused_.quaternion = SflpToAircraftAttitude(glm::quat(q.element.w, q.element.x, q.element.y, q.element.z));
  } else {
    fused_.quaternion = q_sflp_aircraft;
  }

  // 9. Euler outputs from the NED attitude quaternion, using the standard aerospace ZYX extractors
  // (roll about body X, pitch about body Y, yaw about world Z). heading_deg applies the GDL90
  // magnetic-style convention (CW-from-north) via heading_sign + heading_offset_deg.
  const float yaw    = QuatYaw(fused_.quaternion) * kRad2Deg;
  fused_.yaw_deg     = yaw;
  fused_.roll_deg    = QuatRoll(fused_.quaternion) * kRad2Deg;
  fused_.pitch_deg   = QuatPitch(fused_.quaternion) * kRad2Deg;
  fused_.heading_deg = Wrap360(config_.heading_sign * yaw + config_.heading_offset_deg);
  valid_ = true;
}
