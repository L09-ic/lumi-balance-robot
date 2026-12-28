#ifndef FULL_LIGHTS_H
#define FULL_LIGHTS_H
#include <stdint.h>

/* Same four states used by Fixed_Balance R30 (and its stand.c). */
typedef enum { LED_WAIT, LED_READY, LED_HOLD, LED_STOP } LightState;
typedef enum { RC_LOST, RC_LOW, RC_MIDDLE, RC_HIGH } SwitchPos;

/* Initialise TIM1/TIM2 + all three WS2812 strips (battery strip on PE09,
 * two 30-LED strips on PA00/PA02). */
void lights_init(void);

/* R30-compatible state indication on the two 30-LED strips (PA00/PA02).
 * READY/MONITOR is blue (the previous ambient-blue look); HOLD green,
 * calibration/wait yellow, fault/stop red. The battery strip is independent
 * and continues to show SoC via App/battery_led.c. */
void lights_wait_hint(unsigned code, uint32_t now);
void lights_show(LightState state, SwitchPos sw, uint32_t now);
#endif
