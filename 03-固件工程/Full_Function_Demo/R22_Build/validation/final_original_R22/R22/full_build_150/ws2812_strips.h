/* WS2812 strip stub: lights_show() records the colour instead of clocking PWM
 * into DMA.  g_strip_* and the error counters satisfy stand.c's [ERR] line. */
#ifndef HOST_FULL_WS2812_STRIPS_H
#define HOST_FULL_WS2812_STRIPS_H
#include <stdint.h>

typedef struct {
    const char *name;
    uint8_t r, g, b;
    uint32_t shows;
    uint32_t error_count;
} WS2812_Strip_t;

extern WS2812_Strip_t g_strip_battery;
extern WS2812_Strip_t g_strip_ambient1;
extern WS2812_Strip_t g_strip_ambient2;

void WS2812_StripsInit(void);
void WS2812_SetAll(WS2812_Strip_t *strip, uint8_t r, uint8_t g, uint8_t b);
void WS2812_Show(WS2812_Strip_t *strip);
uint32_t WS2812_GetErrorCount(WS2812_Strip_t *strip);
#endif /* HOST_FULL_WS2812_STRIPS_H */
