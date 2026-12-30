#pragma once
// Minimal FreeRTOS task shim for host unit tests. Tasks are never started.

#include <stdint.h>

#define pdMS_TO_TICKS(ms) (ms)
static inline void vTaskDelay(uint32_t ticks) { (void)ticks; }
static inline int xTaskCreatePinnedToCore(void (*fn)(void *), const char *name,
                                          uint32_t stack, void *arg, int prio,
                                          void *handle, int core)
{
    (void)fn; (void)name; (void)stack; (void)arg; (void)prio; (void)handle; (void)core;
    return 1;
}
