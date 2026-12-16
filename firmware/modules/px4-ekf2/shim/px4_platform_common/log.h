// adsbee shim: PX4's logging macros for the EKF2 core. With MODULE_NAME defined (ekf2_adsbee_config.h),
// estimator_interface.h maps every ECL_INFO/WARN/ERR/DEBUG message to PX4_DEBUG, as in PX4, whose default and
// release builds compile PX4_DEBUG out. The messages report estimator events (fusion started or stopped, state
// resets); the estimator's control, fault and reset status carry most of them for the code that runs it, but not
// dropped samples ("data too fast") or numerical-error covariance resets.
//
// - ESP-IDF: ESP_LOGD with tag "ekf2", compiled out unless the build's log level includes DEBUG (LOG_LOCAL_LEVEL
//   for these sources, or CONFIG_LOG_MAXIMUM_LEVEL for the whole project), then printed once the run-time level
//   allows it (esp_log_level_set("ekf2", ESP_LOG_DEBUG)). ESP_LOG writes to the console from inside the filter step
//   and can stall it while the console drains: for debugging only.
// - Elsewhere (host builds): printf with -DADSBEE_EKF2_VERBOSE=1, otherwise compiled out.
#pragma once

#if defined(ESP_PLATFORM)
#include "esp_log.h"
#define PX4_DEBUG(FMT, ...) ESP_LOGD("ekf2", FMT, ##__VA_ARGS__)
#elif defined(ADSBEE_EKF2_VERBOSE) && ADSBEE_EKF2_VERBOSE
#include <cstdio>
#define PX4_DEBUG(FMT, ...) printf("ekf2: " FMT "\n", ##__VA_ARGS__)
#else
#define PX4_DEBUG(FMT, ...) \
    do {                    \
    } while (0)
#endif
#define PX4_INFO PX4_DEBUG
#define PX4_WARN PX4_DEBUG
#define PX4_ERR PX4_DEBUG
