/* Only task.h API mentioned by stand.c/host replay; nothing is scheduled. */
#ifndef HOST_FULL_TASK_H
#define HOST_FULL_TASK_H
#include "FreeRTOS.h"
typedef void *TaskHandle_t;
static inline void vTaskDelete(TaskHandle_t task) { (void)task; }
static inline void vTaskDelay(TickType_t ticks) { (void)ticks; }
#endif /* HOST_FULL_TASK_H */
