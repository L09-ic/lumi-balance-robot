#include "lights.h"
#include "tim.h"
#include "ws2812_strips.h"

#define STATE_REPEAT_FRAMES 3U
#define STATE_REPEAT_GAP_MS 4U

void lights_init(void)
{
    MX_TIM1_Init();          /* PE09 battery strip (TIM1_CH1) */
    MX_TIM2_Init();          /* PA00/PA02 state/ambient strips (TIM2_CH1/CH3) */
    WS2812_StripsInit();
}

/* One solid colour per state, same as Fixed_Balance R30.
 * Index order matches LightState: WAIT=yellow, READY=blue, HOLD=green,
 * STOP=red. */
void lights_show(LightState state, SwitchPos sw, uint32_t now)
{
    static uint32_t last;
    static unsigned repeats;
    static int sent;
    static LightState previous;
    static const uint8_t rgb[][3]={
        {255,115,0}, {0,0,255}, {0,255,0}, {255,0,0}
    };
    unsigned i;
    (void)sw;

    if (!sent || state != previous)
    {
        previous = state;
        sent = 1;
        repeats = STATE_REPEAT_FRAMES;
        last = now;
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
        WS2812_SetAll(strip, rgb[state][0], rgb[state][1], rgb[state][2]);
        WS2812_Show(strip);
    }
    if (repeats > 0U) repeats--;
}
