#pragma once

// Just enough of FreeRTOS to run one task: locks are always free, nothing ever preempts.

#include <climits>
#include <cstdint>
#include <cstring>

#include "esp_timer.h"

typedef int BaseType_t;
typedef uint32_t TickType_t;
typedef void* SemaphoreHandle_t;
typedef int portMUX_TYPE;

#define pdTRUE               1
#define portMAX_DELAY        0xFFFFFFFFu
#define portTICK_PERIOD_MS   1
#define pdMS_TO_TICKS(ms)    (ms)
#define IRAM_ATTR

#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(mux)      ((void)(mux))
#define portEXIT_CRITICAL(mux)       ((void)(mux))

inline SemaphoreHandle_t xSemaphoreCreateMutex() {
    static int mutex;
    return &mutex;
}
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) { return pdTRUE; }
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
inline void vSemaphoreDelete(SemaphoreHandle_t) {}
inline TickType_t xTaskGetTickCount() { return esp_timer_get_time() / 1000; }
inline void vTaskSuspendAll() {}
inline BaseType_t xTaskResumeAll() { return pdTRUE; }
