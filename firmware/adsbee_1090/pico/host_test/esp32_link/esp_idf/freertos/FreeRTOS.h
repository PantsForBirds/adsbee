#pragma once

// Just enough of FreeRTOS to run one task: locks are always free, nothing ever preempts.

#include <climits>
#include <cstdint>
#include <cstring>

typedef int BaseType_t;
typedef uint32_t TickType_t;
typedef void* SemaphoreHandle_t;

#define pdTRUE               1
#define portMAX_DELAY        0xFFFFFFFFu
#define portTICK_PERIOD_MS   1
#define pdMS_TO_TICKS(ms)    (ms)
#define IRAM_ATTR

inline SemaphoreHandle_t xSemaphoreCreateMutex() {
    static int mutex;
    return &mutex;
}
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) { return pdTRUE; }
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
inline void vSemaphoreDelete(SemaphoreHandle_t) {}
inline TickType_t xTaskGetTickCount() { return 0; }
inline void vTaskSuspendAll() {}
inline BaseType_t xTaskResumeAll() { return pdTRUE; }
