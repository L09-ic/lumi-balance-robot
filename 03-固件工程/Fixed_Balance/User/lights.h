#ifndef STAND_LIGHTS_H
#define STAND_LIGHTS_H
#include <stdint.h>

typedef enum { LED_WAIT, LED_READY, LED_HOLD, LED_STOP } LightState;
typedef enum { RC_LOST, RC_LOW, RC_MIDDLE, RC_HIGH } SwitchPos;

void lights_init(void);
void lights_show(LightState state, SwitchPos sw, uint32_t now);
#endif
