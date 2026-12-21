// adsbee shim: the PX4 Kconfig choices for EKF2 (PX4 puts these in px4_boardconfig.h). Force-included into
// every EKF2 translation unit (-include ekf2_adsbee_config.h). Each option compiles in an aid source or state
// handling; what is fused is then chosen at run time by the estimator's parameters and FusionControl.
#pragma once

// Selects estimator_interface.h's PX4 logging path (shim/px4_platform_common/log.h) instead of its printf fallback.
// Elsewhere MODULE_NAME only gates CONFIG_EKF2_AUX_GLOBAL_POSITION code, which is off.
#define MODULE_NAME "adsbee_ekf2"

// GNSS velocity and position, and the EKF-GSF yaw estimator (heading from GNSS motion, no magnetometer needed).
#define CONFIG_EKF2_GNSS 1
// Barometric height.
#define CONFIG_EKF2_BAROMETER 1
// Magnetometer: heading or 3-axis fusion with the earth field and body bias states, the world magnetic model
// (declination, inclination, strength) and the field checks. EKF2_MAG_TYPE-style selection at run time:
// AUTO, HEADING, NONE or INIT (heading initialization only).
#define CONFIG_EKF2_MAGNETOMETER 1
// Wind states. Nothing observes wind at run time (airspeed, sideslip and drag fusion are compiled in but fuse
// nothing), so the wind states stay at zero. CONFIG_EKF2_MAGNETOMETER and CONFIG_EKF2_WIND must match the state vector
// of the committed SymForce output (python/ekf_derivation/generated), which has both; PX4 regenerates it when either
// is off.
#define CONFIG_EKF2_WIND 1
// Terrain handling (the terrain state itself is always in the SymForce state vector). With no range finder or
// optical flow the terrain estimate is never valid and nothing observes it; what is used is the height of the
// last ground contact (in_air false), which the magnetometer logic needs: 3-axis fusion (AUTO) starts only after
// the in-flight field alignment, at 1.5 m above that height. Without this option AUTO never leaves heading fusion.
// PX4's Kconfig only offers terrain with a range finder or optical flow; this combination is deliberate.
#define CONFIG_EKF2_TERRAIN 1

// Air data, for the EKF-GSF yaw estimator only. The airspeed option holds the only code that gives the yaw
// estimator a true airspeed, which it needs to compensate the centripetal acceleration in fixed-wing turns: with
// fixed_wing set it takes ekf2_gsf_tas in flight (default 15 m/s; the caller can write the GNSS ground speed there
// each epoch) and 0 on the ground; without fixed_wing nothing changes. Airspeed needs sideslip and wind (Kconfig),
// and in v1.18.0 also drag fusion to compile. None of the three fuses anything here: airspeed fusion needs airspeed
// samples (there is no sensor) and FusionControl aspd enabled (default off), synthetic sideslip needs
// ekf2_fuse_beta (default 0; it assumes coordinated flight with the body x axis in the airflow) and drag fusion
// needs ekf2_drag_ctrl (default 0; it then makes its own samples from the accelerometer, a multirotor model). The
// three add their aid-source state to Ekf (+336 bytes on the ESP32-S3).
#define CONFIG_EKF2_AIRSPEED 1
#define CONFIG_EKF2_SIDESLIP 1
#define CONFIG_EKF2_DRAG_FUSION 1

// Off:
// - CONFIG_EKF2_BARO_COMPENSATION: static-pressure error model driven by the wind-relative velocity.
// - CONFIG_EKF2_GNSS_YAW: dual-antenna GNSS heading.
// - CONFIG_EKF2_GRAVITY_FUSION: accelerometer as a gravity observation, which is wrong in sustained turns.
// - CONFIG_EKF2_EXTERNAL_VISION, CONFIG_EKF2_OPTICAL_FLOW, CONFIG_EKF2_RANGE_FINDER, CONFIG_EKF2_AUXVEL,
//   CONFIG_EKF2_AUX_GLOBAL_POSITION, CONFIG_EKF2_RANGING_BEACON: no such sensors.
