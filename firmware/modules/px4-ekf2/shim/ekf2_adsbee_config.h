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
// AUTO, HEADING, NONE or INIT (heading initialisation only).
#define CONFIG_EKF2_MAGNETOMETER 1
// Wind states. Nothing in this configuration observes wind (no airspeed, sideslip or drag fusion), so the wind
// states stay at zero. CONFIG_EKF2_MAGNETOMETER and CONFIG_EKF2_WIND must match the state vector of the committed
// SymForce output (python/ekf_derivation/generated), which has both; PX4 regenerates it when either is off.
#define CONFIG_EKF2_WIND 1
// Terrain handling (the terrain state itself is always in the SymForce state vector). With no range finder or
// optical flow the terrain estimate is never valid and nothing observes it; what is used is the height of the
// last ground contact (in_air false), which the magnetometer logic needs: 3-axis fusion (AUTO) starts only after
// the in-flight field alignment, at 1.5 m above that height. Without this option AUTO never leaves heading fusion.
// PX4's Kconfig only offers terrain with a range finder or optical flow; this combination is deliberate.
#define CONFIG_EKF2_TERRAIN 1

// Off:
// - CONFIG_EKF2_AIRSPEED, CONFIG_EKF2_SIDESLIP: no airspeed sensor; synthetic sideslip assumes the body x axis is
//   aligned with the airflow and the flight is coordinated. Airspeed needs sideslip and wind (Kconfig), and in
//   v1.18.0 also CONFIG_EKF2_DRAG_FUSION to compile.
// - CONFIG_EKF2_DRAG_FUSION: multirotor drag model.
// - CONFIG_EKF2_BARO_COMPENSATION: static-pressure error model driven by the wind-relative velocity.
// - CONFIG_EKF2_GNSS_YAW: dual-antenna GNSS heading.
// - CONFIG_EKF2_GRAVITY_FUSION: accelerometer as a gravity observation, which is wrong in sustained turns.
// - CONFIG_EKF2_EXTERNAL_VISION, CONFIG_EKF2_OPTICAL_FLOW, CONFIG_EKF2_RANGE_FINDER, CONFIG_EKF2_AUXVEL,
//   CONFIG_EKF2_AUX_GLOBAL_POSITION, CONFIG_EKF2_RANGING_BEACON: no such sensors.
