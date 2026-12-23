/* Minimal FreeRTOS types for stand.c under FIXED_HOST.  No scheduler runs.
 * The control loop is driven tick-by-tick by replay_full.c's run_tick(), which
 * mirrors stand_task()'s body. */
#ifndef HOST_FULL_FREERTOS_H
#define HOST_FULL_FREERTOS_H
#include <stdint.h>

typedef uint32_t TickType_t;
typedef long BaseType_t;
typedef unsigned long UBaseType_t;

#define portMAX_DELAY ((TickType_t)0xffffffffU)
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
#define pdFAIL 0
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#endif /* HOST_FULL_FREERTOS_H */
