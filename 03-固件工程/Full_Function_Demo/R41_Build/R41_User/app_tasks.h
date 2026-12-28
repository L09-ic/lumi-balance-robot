#ifndef FULL_APP_TASKS_H
#define FULL_APP_TASKS_H

/* Create the FreeRTOS application tasks.  Must be called after log_init(),
 * ctrl_tick_init() and all hardware/demo init, immediately before
 * vTaskStartScheduler() in main.c. */
void app_tasks_create(void);

#endif /* FULL_APP_TASKS_H */
