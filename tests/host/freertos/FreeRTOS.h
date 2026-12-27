#pragma once
#include <cstdint>

using TickType_t = uint32_t;
using BaseType_t = int;
using TaskHandle_t = void*;
constexpr int pdTRUE = 1, pdPASS = 1;

inline TickType_t pdMS_TO_TICKS(uint32_t ms) { return ms; }
inline int xTaskCreate(void (*)(void*), const char*, int, void*, int, TaskHandle_t*) { return 0; }
inline void ulTaskNotifyTake(int, TickType_t) {}
inline void xTaskNotifyGive(TaskHandle_t) {}
inline void vTaskSuspend(TaskHandle_t) {}
inline void vTaskDelete(TaskHandle_t) {}
