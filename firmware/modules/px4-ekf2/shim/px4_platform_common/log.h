// adsbee shim: PX4's logging macros for the EKF2 core. With MODULE_NAME defined (ekf2_adsbee_config.h),
// estimator_interface.h maps ECL_INFO/WARN/ERR/DEBUG to PX4_DEBUG. Default: compiled out, because upstream's printf
// fallback would print from inside a filter step, which can block it on a slow UART console. Build with
// -DADSBEE_EKF2_VERBOSE=1 to print them (host debugging).
#pragma once

#if defined(ADSBEE_EKF2_VERBOSE) && ADSBEE_EKF2_VERBOSE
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
