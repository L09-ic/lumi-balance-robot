#include "app_tasks.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "demo_config.h"
#include "ctrl_tick.h"
#include "log.h"
#include "stand.h"
#include "battery.h"
#include "battery_led.h"
#include "led_rc.h"
#include "led_driver_test.h"
#include "ambient_led.h"
#include "tof.h"
#include "tof_config.h"

/* Task priorities (configMAX_PRIORITIES = 7, idle = 0):
 *   5 ControlTask   500 Hz via TIM15 binary semaphore, R30 state machine + balance
 *   4 TelemetryTask drains the non-blocking USART1 ring buffer
 *   3 AuxTask       10 ms: battery ADC update + VRA LED brightness
 *   2 LedTask       200 ms: battery strip update
 */
#define PRIO_CONTROL    5U
#define PRIO_TELEMETRY  4U
#define PRIO_AUX        3U
#define PRIO_LED        2U

#define STACK_CONTROL   1024U
#define STACK_TELEMETRY 256U
#define STACK_AUX       512U
#define STACK_LED       512U

static void ControlTask(void *arg)
{
    (void)arg;
    stand_task(NULL);
    for (;;)
    {
        vTaskDelete(NULL);
    }
}

static void TelemetryTask(void *arg)
{
    log_task(arg);
    vTaskDelete(NULL);
}

static void AuxTask(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    (void)arg;
    for (;;)
    {
        Battery_Update();
#if (LED_DRIVER_TEST_ENABLE != 0)
        LEDDriver_Update();
#else
        LEDRC_Update();
#endif
        /* Front ToF obstacle warning: non-blocking pulsed beep while not
         * TRIPPED/LED_STOP and distance <= TOF_FRONT_ALERT_ENTER_MM (LED
         * gradient is driven from lights_show in the control task). */
        Tof_UpdateAlert(stand_tof_alert_enabled(), HAL_GetTick());
        vTaskDelayUntil(&last, pdMS_TO_TICKS(BATTERY_SAMPLE_PERIOD_MS));
    }
}

static void LedTask(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    (void)arg;
    for (;;)
    {
#if (DEMO_LED_STATIC_TEST == 0)
        BatteryLED_Update();
#endif
        AmbientLED_Update();
        vTaskDelayUntil(&last, pdMS_TO_TICKS(LED_REFRESH_PERIOD_MS));
    }
}

void app_tasks_create(void)
{
    if (xTaskCreate(ControlTask, "ctrl", STACK_CONTROL, NULL,
                    PRIO_CONTROL, NULL) != pdPASS)
        Error_Handler();
    if (xTaskCreate(TelemetryTask, "log", STACK_TELEMETRY, NULL,
                    PRIO_TELEMETRY, NULL) != pdPASS)
        Error_Handler();
    if (xTaskCreate(AuxTask, "aux", STACK_AUX, NULL,
                    PRIO_AUX, NULL) != pdPASS)
        Error_Handler();
    if (xTaskCreate(LedTask, "led", STACK_LED, NULL,
                    PRIO_LED, NULL) != pdPASS)
        Error_Handler();
}
