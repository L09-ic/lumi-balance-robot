#ifndef STAND_LIGHTS_H
#define STAND_LIGHTS_H
#include <stdint.h>

typedef enum {
    LED_BOOT, LED_NO_RC, LED_FEEDBACK, LED_CONFIG, LED_POSE, LED_LOW,
    LED_READY, LED_STARTING, LED_HOLD, LED_STOP, LED_IMU, LED_CAL, LED_HUB_READY
} LightState;
typedef enum { RC_LOST, RC_LOW, RC_MIDDLE, RC_HIGH } SwitchPos;

void lights_init(void);
void lights_show(LightState state, SwitchPos sw, uint32_t now);
#endif
