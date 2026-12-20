#include "lights.h"
#include "tim.h"
#include "ws2812_strips.h"
#ifndef FIXED_HOST
#include "tof.h"
#include "tof_config.h"
#endif
#include <string.h>

#define STATE_REPEAT_FRAMES 3U
#define STATE_REPEAT_GAP_MS 4U

void lights_init(void)
{
    MX_TIM1_Init();          /* PE09 battery strip (TIM1_CH1) */
    MX_TIM2_Init();          /* PA00/PA02 state/ambient strips (TIM2_CH1/CH3) */
    WS2812_StripsInit();
}

/* State colours (same as Fixed_Balance R30), plus the R6 front ToF warning:
 *   any state except LED_STOP, front sensor valid, distance < FAR:
 *   target strip(s) interpolate green (far) -> red (<= TOF_FRONT_WARN_NEAR_MM).
 * In other states, or when the sensor is offline/invalid, the normal state
 * colour is shown.  The three-copy refresh logic is reused whenever the
 * target colour (including a gradient step) changes. */
void lights_show(LightState state, SwitchPos sw, uint32_t now)
{
    static uint32_t last;
    static unsigned repeats;
    static int sent;
    static LightState previous;
    static uint8_t shown[2][3];
    static const uint8_t rgb[][3]={
        {255,115,0}, {0,0,255}, {0,255,0}, {255,0,0}
    };
    uint8_t target[2][3];
    unsigned i;
    (void)sw;

    for (i=0;i<2;i++)
    {
        target[i][0]=rgb[state][0];
        target[i][1]=rgb[state][1];
        target[i][2]=rgb[state][2];
    }
#ifndef FIXED_HOST
    if (state != LED_STOP)
    {
        TofSample front;
        if (Tof_Get(TOF_CH_FRONT, &front) && front.valid &&
            front.distance_mm < TOF_FRONT_WARN_FAR_MM)
        {
            uint8_t r,g,b;
            Tof_WarningColor(front.distance_mm, &r, &g, &b);
            for (i=0;i<2;i++)
            {
                if ((TOF_FRONT_LED_MASK & (1U<<i)) != 0U)
                {
                    target[i][0]=r;
                    target[i][1]=g;
                    target[i][2]=b;
                }
            }
        }
    }
#endif

    if (!sent || state != previous ||
        memcmp(target, shown, sizeof(target)) != 0)
    {
        previous = state;
        sent = 1;
        repeats = STATE_REPEAT_FRAMES;
        last = now;
        memcpy(shown, target, sizeof(target));
    }
    else if (repeats == 0U || (now - last) < STATE_REPEAT_GAP_MS)
    {
        return;
    }
    else
    {
        last = now;
    }

    for (i=0;i<2;i++)
    {
        WS2812_Strip_t *strip = i ? &g_strip_ambient2 : &g_strip_ambient1;
        WS2812_SetAll(strip, target[i][0], target[i][1], target[i][2]);
        WS2812_Show(strip);
    }
    if (repeats > 0U) repeats--;
}
