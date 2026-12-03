#pragma once

#include <cstdint>

#include "unaided_turn_gate.hh"
#include "ahrs_source.hh"
#include "fusion/Fusion.h"
#include "glm/glm.hpp"
#include "glm/gtc/quaternion.hpp"
#include "lsm6dsv.hh"
#include "mmc5603.hh"

// Sensor fusion: merge the IMU's gravity-referenced SFLP quaternion with the
// magnetometer into a single orientation quaternion referenced to gravity AND
// magnetic north (a standard AHRS attitude).
//
// Approach (yaw-correction, NOT a from-scratch AHRS): the LSM6DSV SFLP quaternion
// already gives good pitch/roll but its yaw drifts (no magnetometer). We compute
// an absolute magnetic heading from a tilt-compensated eCompass (using the SFLP
// quaternion's roll/pitch for tilt compensation) and steer the SFLP yaw toward it
// with a complementary filter. Hard-iron offsets are auto-calibrated live from the
// running per-axis min/max of the field while the device is rotated.
//
// The fused quaternion is the raw SFLP body->world attitude quaternion (fed directly
// to the standard aerospace ZYX extractors; see SflpToAircraftAttitude in the .cpp),
// with only a fixed device->aircraft mounting trim applied. Euler outputs follow the
// GDL90 AHRS conventions: heading magnetic 0-360, pitch + = nose/top up, roll + =
// right side down. The mounting trim is a single fixed rotation in Config, not a
// per-attitude fit.
//
// ATTITUDE SOURCE: the SFLP is a gravity-referenced 6-axis filter, so in a coordinated turn (specific force
// along body Z, no lateral g) it slowly levels the attitude mid-turn. The attitude is therefore computed here
// by the x-io Fusion AHRS (fusion/, MIT, revised Mahony filter with acceleration rejection) from the IMU's
// 120 Hz FIFO accel + gyro samples. Before the accelerometer correction, the kinematic acceleration of
// flying forward at the GNSS ground speed is removed (the classic GPS-aided centripetal compensation, as in
// ArduPilot's DCM "fly forward" mode): a = V * turn rate, horizontal and square to the nose, plus the
// ground-speed change along the nose when not turning. The turn rate is the gyro rate about the estimated
// vertical, low-passed, so body wobble in turbulence (which doesn't turn the flight path) isn't multiplied
// by V. The accelerometer is low-passed against engine vibration first. The correction then sees gravity
// only. Its
// quaternion has the SFLP's conventions (sensor frame -> Z-up world) and goes through the same mounting trim
// and extractors. Without GNSS the compensation is off and Fusion's acceleration rejection carries short
// manoeuvres. If no FIFO samples arrive, or with Config::ahrs_enabled = false, the SFLP quaternion is used
// as before.
//
// This object OWNS references to the IMU and magnetometer drivers and is the single
// integration point: Update() drives mag.Update() and reads both sensors. (The IMU
// quaternion is refreshed asynchronously by the IMU's INT2 reader task, so the IMU
// is only read, never Update()'d here.)
//
// FRAME / SIGN ASSUMPTIONS are all funnelled through Config so they can be flipped
// on the bench without touching the algorithm. Defaults are best-effort; each is
// flagged VERIFY-ON-HARDWARE in the .cpp.

class SensorFusion : public AHRSSource {
 public:
  struct Config {
    // ---- Mag sensor-frame -> IMU body-frame orientation ----
    // Proper rotation taking a raw magnetometer sample into the IMU body frame.
    // Board geometry (both chips +Z out the device back; IMU +Y = device down,
    // mag +X = device up) is a -90 deg rotation about the shared +Z axis:
    //   IMU_X<-+magY, IMU_Y<--magX, IMU_Z<-+magZ.  (VERIFY ON HARDWARE)
    glm::quat mag_to_imu = glm::angleAxis(glm::radians(-90.f), glm::vec3(0.f, 0.f, 1.f));

    // ---- Mag hard-iron seed offsets (gauss, body frame) ----
    float seed_offset_g[3] = {0.f, 0.f, 0.f};

    // ---- Frame / sign conventions (VERIFY ON HARDWARE) ----
    // NOTE: the AHRS attitude output does NOT use this flag. The SFLP game rotation vector is fed
    // RAW to the extractors (see SflpToAircraftAttitude) — conjugating it inverts the rotation and
    // cross-couples roll with yaw. This flag is only consumed by the (currently disabled)
    // mag/eCompass path below, where it controls the eCompass tilt-compensation frame.
    bool  imu_quat_conjugate = true;

    // ---- Device-body -> aircraft-body mounting rotation (VERIFY ON HARDWARE) ----
    // Right-multiplied onto the raw SFLP attitude quaternion (see SflpToAircraftAttitude). This is
    // a pure yaw-independent trim for the physical mounting: it aligns the device axes to the
    // aircraft convention but does NOT affect the roll<->yaw decoupling.
    //
    // Composed from two bench-fit steps:
    //   1. 180 deg about the (1,1,0) diagonal — undoes the raw frame's roll<->pitch swap + inversion
    //      (with identity: right-wing-down read as nose-down and level read upside down).
    //   2. -90 deg about the aircraft right/pitch axis (Y) — re-zeros pitch so the device held with
    //      its nose pointing straight up reads as level (pitch 0).
    // Net = angleAxis(180,(1,1,0)) * angleAxis(-90,(0,1,0)) = quat(0.5, 0.5, 0.5, -0.5).
    // NOTE: with the nose-up reference, device lean fwd/back -> AHRS pitch, but device roll about
    // its long axis -> AHRS yaw and device yaw -> AHRS roll (roll/yaw swap at this orientation, by
    // design choice).
    glm::quat body_mount =
        glm::angleAxis(glm::radians(180.f), glm::normalize(glm::vec3(1.f, 1.f, 0.f))) *
        glm::angleAxis(glm::radians(-90.f), glm::vec3(0.f, 1.f, 0.f));

    // Heading is CW-from-north (opposite chirality to the right-handed yaw the
    // extractor produces), so it carries its own sign. -1 makes CW rotation increase
    // the reported heading. This is the dedicated GDL90 heading mechanism, kept
    // separate from the attitude transform (body_mount).
    float heading_sign       = -1.f;   // +1 = CW-from-North; -1 to invert
    float declination_deg    = 0.f;    // add for true north
    // Constant heading offset (deg) for the GDL90 heading. Bench-trim against a known
    // heading so North reads ~0. If CW rotation makes heading DECREASE, flip
    // heading_sign above.
    float heading_offset_deg = 0.f;

    // ---- Complementary filter (mag steers the drifting SFLP yaw) ----
    // Master switch for the mag yaw correction. When false, the fused output is pure
    // IMU attitude (yaw_offset_ stays 0) and the mag is read but not fused. Disabled
    // for now while the magnetometer readings are still suspect.
    bool  mag_correction_enabled = false;
    float tau_sec  = 2.0f;    // mag time constant; if >0 used instead of mag_gain
    float mag_gain = 0.02f;   // fixed per-update blend when tau_sec <= 0

    // ---- Hard-iron auto-calibration heuristic ----
    float min_span_gauss = 0.3f;   // per-axis min-max span required to trust heading
    float min_mag_gauss  = 0.05f;  // reject near-zero field

    // ---- ESP32 AHRS (Fusion) on the IMU FIFO samples; see the class comment ----
    bool  ahrs_enabled = true;          // false = previous behaviour: the SFLP quaternion
    float ahrs_gain = 0.5f;             // Fusion gain: accelerometer correction rate, 1/s (time constant 2 s)
    float ahrs_accel_rejection_deg = 10.f;  // ignore the accelerometer while it disagrees by more than this
    float ahrs_rejection_timeout_s = 10.f;  // ...for at most this long (then Fusion's recovery re-trusts it)
    float ahrs_gyro_range_dps = 1000.f;     // = Lsm6dsv gyro full scale; Fusion restarts after overrange
    float ahrs_sflp_fallback_s = 0.5f;      // no FIFO samples for this long -> use the SFLP quaternion
    // Aircraft nose in the frame SflpToAircraftAttitude produces. With body_mount above (Z-up world, pitch +
    // = nose up) that frame is X aft, Y right, Z up, so the nose is -X; body_mount * nose_aircraft = +Z in
    // the sensor frame (out of the device back, which faces forward when the screen faces the pilot).
    glm::vec3 nose_aircraft{-1.f, 0.f, 0.f};
    // Gyro bias learning (FusionBias) only at rest: VQF's rest detector (Laidig & Seel, vqf.cpp: gyro and
    // accelerometer within rest_*_th of their low-pass for rest_min_s, low-passed gyro within 2 dps of the bias)
    // plus ArduPilot EKF3's |accel| - 1 g test, on the vibration-filtered (accel_lpf_hz) signals. In flight a slow
    // turn in calm air passes any IMU-only test, so the GNSS decides:
    //  - GNSS valid and below bias_max_ground_speed_mps: learned and confirmed, and saved to NVS (at most every
    //    bias_save_interval_s, after bias_save_rest_s of confirmed rest). The saved bias is restored at boot.
    //  - no GNSS (bench, or before the first fix): learned provisionally. If the first fix then shows flying
    //    speed (bias_airborne_speed_mps), it was learned in flight: back to the last confirmed / saved bias.
    //    Meanwhile it is kept within bias_provisional_max_dps of that bias (temperature drift, not a slow turn).
    float bias_max_ground_speed_mps = 2.5f;
    float rest_gyro_th_dps = 2.f;
    float rest_accel_th_g = 0.05f;      // 0.5 m/s^2
    float rest_accel_norm_th_g = 0.1f;  // | |a| - 1 g |
    float rest_filter_tau_s = 0.5f;
    float rest_min_s = 1.5f;
    float bias_airborne_speed_mps = 12.f;
    float bias_provisional_max_dps = 0.3f;  // with a confirmed / saved bias, a provisional one stays this close to it
    float bias_save_rest_s = 30.f;
    float bias_save_interval_s = 600.f;
    float bias_save_min_change_dps = 0.02f;
    float gnss_accel_window_s = 2.f;    // along-track acceleration = speed change over this window
    float along_track_max_turn_dps = 2.f;  // ...used only below this turn rate (in a turn, wind changes the
                                           // ground speed without any acceleration along the nose)
    float turn_rate_tau_s = 1.f;        // low-pass of the turn rate for the turn detection (straight / unaided)
    float accel_lpf_hz = 2.f;           // accelerometer low-pass (engine vibration) before the AHRS
    float accel_match_tau_s = 2.f;      // world-frame smoothing of the lateral (accelerometer - kinematic acc.)

    // ---- Wind estimate (ArduPilot AP_AHRS_Backend::estimate_wind, Premerlani's method) ----
    // The centripetal term is airspeed x turn rate, not ground speed x turn rate (7.6 deg error with 20 kt of
    // wind at 100 kt before). The wind comes from pairs of GNSS velocities and gyro nose headings at least
    // wind_min_turn (0.2 rad = 11.5 deg) apart, in turns: |dV| / |d nose| is the airspeed, the angle between dV
    // and d nose rotates the nose into the GNSS frame (this also absorbs the gyro heading's arbitrary north).
    bool  wind_enabled = true;
    float wind_min_speed_mps = 15.f;    // only in flight
    float wind_min_turn = 0.2f;         // |d nose| between the two samples (ArduPilot: 0.2)
    float wind_pair_timeout_s = 10.f;   // restart the pair if the heading doesn't change this much in this time
    float wind_gain = 0.05f;            // per sample (ArduPilot: 0.05); 1/n for the first samples
    int   wind_valid_samples = 2;
    float wind_timeout_s = 900.f;       // no new sample for this long: invalid (iNav: 15 min)
    float wind_max_mps = 40.f;

    // ---- GNSS velocity-change tilt reference (ArduPilot AP_AHRS_DCM drift_correction, ra_delayed) ----
    // At each GNSS fix the world-frame specific force averaged over the fix interval must point along
    // g + dV/dt from the GNSS. That is wind-free and covers turns, speed changes (take-off roll) and pull-ups in
    // one term. The IMU window is delayed by gnss_latency_s (one 1 Hz interval, DCM's one-interval delay line)
    // to match the GNSS latency. The tilt error feeds back through the gyro (DCM's omega_P), slowly: the fixes
    // are 1 s apart and the speed comes in whole knots. dV is split along and across the air heading
    // (ground velocity - wind) and mapped onto the AHRS's nose / right, so no absolute heading is needed.
    bool  gnss_dv_enabled = true;
    // rad/s per unit (sine) error. DCM uses AHRS_RP_P = 0.2 as its only tilt reference; here it backs up
    // Fusion's accelerometer correction, and with 1 Hz whole-knot GNSS a higher gain mostly adds noise (sim:
    // neutral at 0.05; 0.2 trims a 30 kt wind error without the wind estimate from 10.5 to 8.3 deg but adds
    // ~1-2 deg at roll-out).
    float gnss_dv_gain = 0.05f;
    float gnss_dv_max_error_deg = 15.f; // larger errors are dropped (GNSS glitch)
    float gnss_dv_hold_s = 1.5f;        // the correction is applied until the next fix, at most this long
    bool  gnss_dv_along_track = true;   // dV along the air heading is also the along-track term (else the
                                        // speed change over gnss_accel_window_s)

    // ---- In-flight gyro bias (Mahony integral term, as in ArduPilot DCM and iNav) ----
    // Fusion has no integral term; FusionBias only learns at rest. In flight a residual bias b tilts the attitude
    // by b / gain and, about the vertical, fakes a turn: b x V / g of roll error (0.2 deg/s -> 1 deg at 100 kt).
    // The tilt axes integrate the accelerometer residual; the vertical axis the GNSS track rate against the gyro
    // heading rate (one-interval delayed), in straight flight only. Frozen while turning (a compensation error
    // there is fixed in the body and looks exactly like a bias), above 20 deg/s (DCM's SPIN_RATE_LIMIT), with the
    // accelerometer ignored or in recovery, and without GNSS. Clamped to +-0.5 deg/s per axis (iNav: 0.4) and
    // slew-limited to 0.5 deg/s per minute (DCM's gyro drift rate). Handed back to FusionBias at rest.
    float bias_i_gain = 0.01f;          // 1/s per rad of residual (tilt axes; time constant gain/ki = 50 s)
    float bias_i_yaw_gain = 0.02f;      // per GNSS fix, of the track-rate error (vertical axis, ~50 s)
    float bias_i_max_dps = 0.5f;
    float bias_i_slew_dps_per_min = 0.5f;
    float bias_i_spin_limit_dps = 20.f;
    float bias_i_max_turn_dps = 1.f;    // straight flight: |turn rate| below this

    // ---- Output validity and the GDL90 heading ----
    // The GNSS speed and track arrive about once a second; a fix counts as new when either value changes. Moving
    // with neither changing for gnss_stale_s means the data is stale: no compensation.
    float gnss_stale_s = 5.f;
    float gnss_latency_s = 1.f;         // GNSS fix time -> SetGnss() call; one 1 Hz interval, as in ArduPilot DCM
    // The Stratux 0x4C heading is the gyro heading slaved to the GNSS track (as Stratux does), from this speed
    // (5 kt, Stratux's minGS). The ForeFlight 0x65 heading must be a heading, not a track: it is sent invalid
    // unless the magnetometer heading is valid.
    float track_heading_min_speed_mps = 2.6f;
    float track_heading_gain = 0.2f;    // per GNSS fix
    // Without GNSS compensation the accelerometer correction levels a sustained turn (by 10 s in), so the
    // attitude is reported invalid (as Stratux does without GPS) after unaided_turn_s above unaided_turn_dps, or
    // while Fusion's acceleration recovery trusts an accelerometer it disagrees with, and for invalid_hold_s after.
    float output_tau_s = 0.5f;          // smoothing of the 0x4C slip/skid, turn rate and G (Stratux: 0.1 at 20 Hz)
    float unaided_turn_dps = 0.6f;
    float unaided_turn_s = 4.f;
    float invalid_hold_s = 10.f;
    // t-0579: an alternative "sustained one-way turn" rule (unaided_turn_gate.hh), RAM A/B only
    // (AT+WINGLET_TEST=AHRS,GATE,NEW); the rule above stays the default (it also sets the GDL90 attitude-valid bit).
    float unaided_turn_heading_deg = 20.f;
    float unaided_turn_tau_s = 30.f;
    float unaided_turn_one_way_s = 2.f;

    // ---- dt fallback for the first call / non-positive measured dt ----
    float default_dt_sec = 1.0f / 30.0f;
  };

  struct FusedOrientation {
    // Body->world aircraft attitude quaternion: the raw SFLP game rotation vector with the fixed
    // mounting trim applied (see SflpToAircraftAttitude in the .cpp).
    glm::quat quaternion{1.f, 0.f, 0.f, 0.f};
    float yaw_deg     = 0.f;                    // aerospace ZYX yaw about world Z
    float heading_deg = 0.f;                    // GDL90 magnetic, 0..360, CW-from-north
    float pitch_deg   = 0.f;                    // + = nose/top up
    float roll_deg    = 0.f;                    // + = right side down
  };

  SensorFusion(Lsm6dsv& imu, Mmc5603& mag)
      : SensorFusion(imu, mag, Config{}) {}
  SensorFusion(Lsm6dsv& imu, Mmc5603& mag, const Config& config);

  SensorFusion(const SensorFusion&)            = delete;
  SensorFusion& operator=(const SensorFusion&) = delete;

  // Drives mag.Update(), reads both sensors, self-times dt, and fuses. Call from
  // the main loop in place of a standalone mag.Update().
  void Update();

  // GNSS ground speed and track (deg true) for the centripetal compensation and the 0x4C heading, once per main
  // loop before Update(). valid = false (no GNSS fix, or the position isn't from the GNSS) turns them off.
  void SetGnss(bool valid, float ground_speed_mps, float track_deg);

  // ESP32 AHRS diagnostics (AT+WINGLET_TEST=AHRS).
  struct AhrsStatus {
    bool     active = false;            // attitude from the ESP32 AHRS (false: SFLP)
    uint32_t samples = 0;               // FIFO samples processed since boot
    uint32_t fifo_overruns = 0;
    float    sample_rate_hz = 0.f;
    float    accel_error_deg = 0.f;     // Fusion's accelerometer vs. attitude disagreement
    bool     accel_ignored = false;
    bool     gnss_valid = false;
    float    ground_speed_mps = 0.f;
    float    along_track_accel_mps2 = 0.f;
    glm::vec3 gyro_bias_dps{0.f};
    float    update_us = 0.f;           // last Update()'s AHRS cost
    glm::vec3 up_sensor{0.f};           // AHRS "up" in the sensor frame (Euler-free, for static checks)
    float    sflp_tilt_diff_deg = 0.f;  // angle between the AHRS's and the SFLP's "up"
    bool     gnss_fresh = false;        // GNSS valid and not stale: compensation on
    bool     accel_recovery = false;    // Fusion trusts the accelerometer after the rejection timeout
    bool     attitude_valid = false;    // see IsAttitudeValid()
    bool     at_rest = false;           // rest detector
    bool     gyro_bias_confirmed = false;  // false: provisional (learned without GNSS) or none
    bool     wind_valid = false;
    float    wind_n_mps = 0.f, wind_e_mps = 0.f;  // wind velocity (blowing towards), m/s
    float    airspeed_mps = 0.f;        // horizontal airspeed used for the centripetal term
    float    gnss_dv_error_deg = 0.f;   // last GNSS dV tilt reference error
    glm::vec3 omega_i_dps{0.f};         // in-flight bias correction added to the gyro (sensor frame)
    uint32_t gnss_dv_updates = 0;
    uint32_t gyro_bias_saves = 0;       // NVS writes this boot
    // t-0579 (AT+WINGLET_TEST=AHRS,STATS, reset by ResetRateStats()): how the fusion is stepped.
    // Why the attitude is reported invalid (t-0579, shown on the attitude page): 0 = valid, 1 = turning without GNSS
    // (unaided_turn_s above unaided_turn_dps), 2 = Fusion acceleration recovery; held invalid_left_s more.
    uint8_t  invalid_reason = 0;
    float    invalid_left_s = 0.f;
    float    turn_lpf_dps = 0.f;        // low-passed turn rate the unaided-turn rule tests
    float    unaided_turn_s = 0.f;      // time above unaided_turn_dps without GNSS so far
    float    turn_heading_deg = 0.f;    // t-0579 gate: leaky one-way heading change
    uint32_t invalid_ms[3] = {0, 0, 0}; // time not valid by reason (0: SFLP / no data, 1: turn, 2: recovery)
    uint32_t invalid_arms[3] = {0, 0, 0};  // times a reason (re)started the invalid hold
    uint32_t updates = 0;               // Update() calls
    uint32_t updates_with_samples = 0;  // ... that fused >= 1 FIFO sample
    uint32_t gap_max_us = 0;            // longest time between two Update() calls
    uint32_t batch_max = 0;             // most FIFO samples fused in one Update()
    uint32_t stats_samples0 = 0;        // samples at the reset
    int64_t  stats_t0_us = 0;           // time of the reset
  };
  void ResetRateStats();
  const AhrsStatus& GetAhrsStatus() const { return ahrs_status_; }
  const Config& config() const { return config_; }
  // t-0579: false (default) = the unaided-turn rule above; true = the sustained one-way turn rule (RAM only, A/B).
  void SetNewTurnGate(bool on) { new_turn_gate_ = on; }
  bool NewTurnGate() const { return new_turn_gate_; }
  // Roll / pitch of the SFLP quaternion through the same trim (for comparison with the AHRS).
  float GetSflpRollDeg()  const { return sflp_roll_deg_; }
  float GetSflpPitchDeg() const { return sflp_pitch_deg_; }

  // ---- Getters (always safe; return the last fused result) ----
  const FusedOrientation& GetFusedOrientation() const { return fused_; }
  const glm::quat& GetFusedQuaternion() const { return fused_.quaternion; }
  float GetYawDeg()     const { return fused_.yaw_deg; }
  float GetHeadingDeg() const override { return fused_.heading_deg; }
  float GetPitchDeg()   const override { return fused_.pitch_deg; }
  float GetRollDeg()    const override { return fused_.roll_deg; }

  // IsValid() (AHRSSource): IMU quaternion usable and a fused sample within AHRSSource::kStaleTimeoutUs.
  // Attitude good enough to report as valid (GDL90): IsValid(), and not an uncompensated sustained turn or
  // acceleration recovery (see Config::unaided_turn_dps).
  bool IsAttitudeValid() const override { return IsValid() && attitude_valid_; }
  // Stratux 0x4C heading: the gyro heading slaved to the GNSS track, deg true 0..360.
  float GetTrackHeadingDeg() const override { return track_heading_deg_; }
  bool  IsTrackHeadingValid() const override { return IsValid() && track_heading_valid_; }
  // Stratux 0x4C extras (goflying ahrs_simple.go conventions), NAN while the AHRS isn't running:
  //  slip/skid = atan2(lateral specific force to the right, normal), deg (Stratux AHRSSlipSkid; it sends the
  //  negative); turn rate = gyro rate about the vertical, deg/s, + = right; G = normal specific force, g.
  float GetSlipSkidDeg() const override { return ahrs_status_.active ? slip_skid_deg_ : NAN; }
  float GetTurnRateDps() const override { return ahrs_status_.active ? turn_rate_out_dps_ : NAN; }
  float GetGLoad()       const override { return ahrs_status_.active ? g_load_ : NAN; }
  bool IsCalibrated()   const { return calibrated_; }     // mag span sufficient
  bool IsHeadingValid() const override { return heading_valid_; }  // yaw correction active

  // ---- Mag-only debug headings (phone-compass bearing, 0..360, CW, North up) ----
  // Computed every Update() regardless of mag_correction_enabled, for the debug compass.
  // Level = tilt-compensated (IMU-leveled field); Flat = raw mag X/Y only (no IMU).
  float GetMagHeadingLevelDeg() const { return mag_heading_level_deg_; }
  float GetMagHeadingFlatDeg()  const { return mag_heading_flat_deg_; }
  bool  IsMagHeadingValid()     const { return mag_heading_valid_; }

  glm::vec3 GetHardIronOffsets() const {
    return glm::vec3(offset_[0], offset_[1], offset_[2]);
  }
  // Reset the running min/max (and offsets to the seed); keeps yaw_offset_ so the
  // heading doesn't snap.
  void ResetCalibration();

 protected:
  bool HasAttitude() const override { return valid_; }
  uint64_t LastFusedSampleUs() const override { return static_cast<uint64_t>(fused_sample_us_); }

 private:
  // Rotate a raw field sample from the mag sensor frame into the IMU body frame.
  glm::vec3 RemapMag(const glm::vec3& raw) const;

  // Convert the raw SFLP game rotation vector (already a body->world attitude quaternion) to the
  // aircraft attitude quaternion, applying only config_.body_mount. See the .cpp for details.
  glm::quat SflpToAircraftAttitude(const glm::quat& q_sflp) const;

  Lsm6dsv& imu_;
  Mmc5603& mag_;
  const Config config_;

  FusedOrientation fused_;

  // Hard-iron auto-calibration state.
  float mag_min_[3];
  float mag_max_[3];
  float offset_[3];

  // Complementary-filter state (world-Z yaw correction, radians).
  float yaw_offset_ = 0.f;

  // Mag-only debug headings (deg, phone-compass bearing); see getters above.
  float mag_heading_level_deg_ = 0.f;
  float mag_heading_flat_deg_  = 0.f;
  bool  mag_heading_valid_     = false;

  // Runs the Fusion AHRS on the queued IMU FIFO samples. Returns true if its attitude is usable.
  bool UpdateAhrs(const glm::quat& q_sflp_raw, int64_t now_us);

  // Fusion state.
  FusionAhrs ahrs_;
  FusionBias bias_;
  // Rest detection and the gyro bias (see Config::bias_max_ground_speed_mps).
  glm::vec3  gyro_lpf_dps_{0.f};
  glm::vec3  rest_lp_accel_g_{0.f}, rest_lp_gyro_dps_{0.f};
  float      rest_time_s_ = 0.f;
  float      confirmed_rest_s_ = 0.f;
  bool       bias_provisional_ = false;   // learned without GNSS since the last confirmation
  glm::vec3  bias_reference_dps_{0.f};    // last confirmed or saved bias
  bool       bias_confirmed_ = false;
  glm::vec3  bias_saved_dps_{0.f};
  bool       bias_saved_ = false;
  int64_t    bias_saved_us_ = 0;
  bool LoadGyroBias(glm::vec3* bias_dps);
  void SaveGyroBias(const glm::vec3& bias_dps, int64_t now_us);
  bool       ahrs_configured_ = false;
  bool       ahrs_heading_aligned_ = false;
  int64_t    last_fifo_sample_us_ = 0;
  uint32_t   sflp_count_ = 0;       // IMU quaternions seen
  int64_t    sflp_sample_us_ = 0;   // last new IMU quaternion
  int64_t    fused_sample_us_ = 0;  // newest input of the current attitude: FIFO (AHRS) or IMU quaternion (SFLP)
  glm::vec3  nose_sensor_{0.f, 0.f, 1.f};  // body_mount * nose_aircraft
  glm::vec3  accel_lpf_g_{0.f};            // low-passed accelerometer, g (zero = not started)
  glm::vec3  resid_lpf_g_{0.f};            // accelerometer - kinematic acceleration, low-passed, sensor frame
  glm::vec3  lat_world_g_{0.f};            // ...its lateral component smoothed in the world frame
  bool       match_reset_ = true;
  float      turn_rate_lpf_rps_ = 0.f;     // low-passed rate about the vertical, rad/s, + = left
  AhrsStatus ahrs_status_;
  float      sflp_roll_deg_ = 0.f, sflp_pitch_deg_ = 0.f;

  // GNSS ground speed and the along-track acceleration from its change over gnss_accel_window_s.
  bool    gnss_valid_ = false;           // valid and not stale
  float   ground_speed_mps_ = 0.f;
  float   gnss_track_deg_ = 0.f;
  int64_t gnss_change_us_ = 0;           // last time the speed or track changed (a new fix)
  bool    gnss_fix_pending_ = false;     // new fix, processed by the next UpdateAhrs()
  void ProcessGnssFix(int64_t now_us);

  // Recent gyro (nose) heading, deg CW, unwrapped, in 0.2 s bins, to time-align it with the GNSS fixes
  // (3.2 s: GNSS latency + one fix interval + margin).
  static constexpr int kHistoryBins = 16;
  static constexpr int64_t kHistoryBinUs = 200000;
  struct HistoryBin {
    int64_t   t_us = 0;
    float     heading_deg = 0.f;
    glm::vec3 force_sum_g{0.f};   // world-frame specific force, summed over the bin's samples
    glm::vec3 nose_sum{0.f};      // world-frame horizontal nose, summed
    uint32_t  n = 0;
  };
  glm::vec3 pending_force_sum_g_{0.f}, pending_nose_sum_{0.f};  // this Update()'s samples
  uint32_t  pending_n_ = 0;
  // GNSS dV tilt reference.
  bool      gnss_prev_fix_ = false;
  glm::vec2 gnss_prev_vel_ne_{0.f};
  int64_t   gnss_prev_fix_us_ = 0;
  glm::vec3 dv_error_w_{0.f};     // world-frame tilt error (rotation vector), held until dv_until_us_
  int64_t   dv_until_us_ = 0;
  void GnssDvReference(const glm::vec2& vel_ne, int64_t now_us);
  // In-flight bias integrator.
  glm::vec3 omega_i_dps_{0.f};
  bool      yaw_prev_fix_ = false;
  float     yaw_prev_track_deg_ = 0.f;
  int64_t   yaw_prev_us_ = 0;
  void AddBiasCorrection(const glm::vec3& d_dps, float dt);
  void TrackRateBias(int64_t now_us);
  HistoryBin history_[kHistoryBins];
  int        history_head_ = -1;  // newest bin, -1 = empty
  float      gyro_heading_deg_ = 0.f;   // unwrapped
  void PushHistory(int64_t now_us);
  const HistoryBin* HistoryAt(int64_t t_us) const;  // the bin covering t_us, or nullptr

  // Wind estimate.
  void EstimateWind(const glm::vec2& vel_ne, float nose_heading_deg, int64_t now_us);
  bool      wind_have_last_ = false;
  glm::vec2 wind_last_vel_{0.f}, wind_last_fuse_{0.f};
  int64_t   wind_last_us_ = 0;          // last pair start / sample
  int64_t   wind_sample_us_ = 0;        // last accepted sample
  glm::vec2 wind_ne_{0.f};
  int       wind_samples_ = 0;
  bool      wind_valid_ = false;
  float     airspeed_mps_ = 0.f;

  // 0x4C extras.
  glm::vec3 right_sensor_{1.f, 0.f, 0.f}, up_body_sensor_{0.f, -1.f, 0.f};  // aircraft right / up axes
  float slip_skid_deg_ = 0.f, turn_rate_out_dps_ = 0.f, g_load_ = 1.f;

  // 0x4C heading (gyro heading + track offset) and attitude validity.
  bool    track_offset_init_ = false;
  float   track_offset_deg_ = 0.f;
  float   track_heading_deg_ = 0.f;
  bool    track_heading_valid_ = false;
  bool    attitude_valid_ = false;
  UnaidedTurnGate turn_gate_;     // t-0579
  bool    new_turn_gate_ = false;
  int64_t invalid_until_us_ = 0;
  float   along_track_accel_mps2_ = 0.f;
  float   speed_window_start_mps_ = 0.f;
  int64_t speed_window_start_us_ = 0;  // 0 = no window

  // Self-timed dt.
  int64_t last_update_us_ = 0;  // 0 = first call

  bool valid_         = false;
  bool calibrated_    = false;
  bool heading_valid_ = false;
  bool logged_calibrated_ = false;  // one-shot ESP_LOGI latch
};
