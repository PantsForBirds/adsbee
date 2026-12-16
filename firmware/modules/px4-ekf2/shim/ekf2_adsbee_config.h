// adsbee shim: the PX4 Kconfig choices for EKF2 (PX4 puts these in px4_boardconfig.h). Force-included into
// every EKF2 translation unit (-include ekf2_adsbee_config.h).
//
// Enabled: GNSS velocity+position, barometer, EKF-GSF yaw estimator (built with GNSS). The magnetometer and wind
// states stay compiled in because the committed symforce headers (python/ekf_derivation/generated) contain them;
// turning either off would need a symforce regeneration. The code that drives the core is expected to leave both
// unused (magnetometer fusion off, no airspeed or sideslip source for wind).
#pragma once

// Selects estimator_interface.h's PX4 logging path (shim/px4_platform_common/log.h: silent unless
// ADSBEE_EKF2_VERBOSE) instead of its printf fallback. Elsewhere MODULE_NAME only gates
// CONFIG_EKF2_AUX_GLOBAL_POSITION code, which is off.
#define MODULE_NAME "adsbee_ekf2"

#define CONFIG_EKF2_GNSS 1
#define CONFIG_EKF2_BAROMETER 1
#define CONFIG_EKF2_MAGNETOMETER 1
#define CONFIG_EKF2_WIND 1
// Off: CONFIG_EKF2_GNSS_YAW (dual-antenna yaw), CONFIG_EKF2_AIRSPEED, CONFIG_EKF2_SIDESLIP, CONFIG_EKF2_DRAG_FUSION,
// CONFIG_EKF2_EXTERNAL_VISION, CONFIG_EKF2_OPTICAL_FLOW, CONFIG_EKF2_RANGE_FINDER, CONFIG_EKF2_TERRAIN,
// CONFIG_EKF2_AUXVEL, CONFIG_EKF2_AUX_GLOBAL_POSITION, CONFIG_EKF2_RANGING_BEACON, CONFIG_EKF2_GRAVITY_FUSION,
// CONFIG_EKF2_BARO_COMPENSATION.
