#pragma once
#include "FreeRTOS.h"

struct Mutex {
    bool state;
    bool held;
};

using SemaphoreHandle_t = Mutex*;
SemaphoreHandle_t xSemaphoreCreateMutex();
int xSemaphoreTake(SemaphoreHandle_t mutex, TickType_t timeout);
int xSemaphoreGive(SemaphoreHandle_t mutex);
inline SemaphoreHandle_t xSemaphoreCreateBinary() { return new Mutex{false, true}; }
inline void vSemaphoreDelete(SemaphoreHandle_t handle) { delete handle; }
