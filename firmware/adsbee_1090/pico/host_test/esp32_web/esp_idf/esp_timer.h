#pragma once

#include <cstdint>

extern int64_t model_time_us;  // Set by the test.
inline int64_t esp_timer_get_time() { return model_time_us; }
