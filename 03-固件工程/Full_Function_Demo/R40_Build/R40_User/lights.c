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

#ifndef FIXED_HOST
/* R11: quantised warning colour for the LEDs (the ToF colour itself stays
 * continuous for tests/telemetry).  Quantising to TOF_LED_COLOR_STEP hides
 * small sensor jitter; filtered_mm supplies a short 50% EMA. */
static void warn_color(uint16_t mm, uint8_t *r, uint8_t *g, uint8_t *b)
{
    uint32_t q;
    Tof_WarningColor(mm, r, g, b);
    if (TOF_LED_COLOR_STEP == 0U) return;
    q = ((uint32_t)(*r) + TOF_LED_COLOR_STEP/2U) / TOF_LED_COLOR_STEP * TOF_LED_COLOR_STEP;
    if (q > 255U) q = 255U;
    *r = (uint8_t)q;
    *g = (uint8_t)(255U - q);
    *b = 0U;
}
#endif

void lights_init(void)
{
    MX_TIM1_Init();          /* PE09 battery strip (TIM1_CH1) */
    MX_TIM2_Init();          /* PA00/PA02 state/ambient strips (TIM2_CH1/CH3) */
    WS2812_StripsInit();
}

/* State colours (same as Fixed_Balance R30), plus the R6-R11 ToF warning:
 *   any state except LED_STOP, front/rear sensor valid, distance < FAR:
 *   the FRONT zone of both 30-LED strips follows the front sensor, the REAR
 *   zone follows the rear sensor; each zone interpolates green (far) ->
 *   red (<= TOF_FRONT_WARN_NEAR_MM).  Unaffected zones keep the state colour.
 * The two strips are the left/right side strips; each is split into front and
 * rear zones by Tof_ZoneRange() (R10: 5+5 LEDs, middle 20 stay state colour).
 * R11 flicker control: warning colour uses filtered_mm + quantisation, dynamic
 * updates are limited to one per TOF_LED_UPDATE_MS (40 ms) and sent with
 * TOF_LED_WARN_COPIES (2) frames instead of 3; state changes still send 3. */
static unsigned hint;
void lights_wait_hint(unsigned code, uint32_t now)
{
    static uint32_t start,last;
    static int tracking;
    if (!code) { tracking=0; hint=0; return; }
    if (!tracking) { tracking=1; start=now; last=now; }
    if (now-start>=750U && now-last>=250U) {
        hint=code;
        last=now;
    }
}

void lights_show(LightState state, SwitchPos sw, uint32_t now)
{
    static uint32_t last;
#ifndef FIXED_HOST
    static uint32_t last_warn_update;
#endif
    static unsigned repeats;
    static int sent;
    static LightState previous;
    static unsigned shown_hint;
    unsigned code=state==LED_WAIT && sw==RC_LOW ? hint : 0U;
    static uint8_t shown[2][2][3]; /* [strip][0=front zone, 1=rear zone] */
    static const uint8_t rgb[][3]={
        {255,115,0}, {0,0,255}, {0,255,0}, {255,0,0}
    };
    uint8_t base[3];
    uint8_t front_rgb[3]={0,0,0};
    uint8_t rear_rgb[3]={0,0,0};
    uint8_t target[2][2][3];
    uint8_t front_active=0,rear_active=0;
    unsigned i;
    unsigned z;
    (void)sw;

    base[0]=rgb[state][0];
    base[1]=rgb[state][1];
    base[2]=rgb[state][2];

#ifndef FIXED_HOST
    if (state != LED_STOP)
    {
        TofSample s;
        if (Tof_Get(TOF_CH_FRONT, &s) && s.valid &&
            s.filtered_mm < TOF_FRONT_WARN_FAR_MM)
        {
            warn_color(s.filtered_mm, &front_rgb[0], &front_rgb[1], &front_rgb[2]);
            front_active=1U;
        }
        if (Tof_Get(TOF_CH_REAR, &s) && s.valid &&
            s.filtered_mm < TOF_FRONT_WARN_FAR_MM)
        {
            warn_color(s.filtered_mm, &rear_rgb[0], &rear_rgb[1], &rear_rgb[2]);
            rear_active=1U;
        }
    }
#endif

    for (i=0;i<2;i++)
    {
        for (z=0;z<2;z++)
        {
            const uint8_t *src = (z==0U) ? (front_active ? front_rgb : base)
                                         : (rear_active ? rear_rgb : base);
            target[i][z][0]=src[0];
            target[i][z][1]=src[1];
            target[i][z][2]=src[2];
        }
    }

    if (!sent || state != previous || code!=shown_hint)
    {
        previous = state;
        shown_hint=code;
        sent = 1;
        repeats = STATE_REPEAT_FRAMES;
        last = now;
#ifndef FIXED_HOST
        last_warn_update = now;
#endif
        memcpy(shown, target, sizeof(target));
    }
#ifndef FIXED_HOST
    else if (memcmp(target, shown, sizeof(target)) != 0)
    {
        /* R11: do not repaint for every 94 Hz ToF sample.  Wait for the
         * throttle window, then send 2 copies of the new warning colour. */
        if ((now - last_warn_update) < TOF_LED_UPDATE_MS) return;
        repeats = TOF_LED_WARN_COPIES;
        last = now;
        last_warn_update = now;
        memcpy(shown, target, sizeof(target));
    }
#endif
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
        WS2812_SetAll(strip, base[0], base[1], base[2]);
#ifndef FIXED_HOST
        if (front_active || rear_active)
        {
            uint16_t n = WS2812_GetLedCount(strip);
            uint8_t front_at0 = i ? TOF_STRIP2_FRONT_AT_INDEX0 : TOF_STRIP1_FRONT_AT_INDEX0;
            uint16_t first,count,j;
            if (front_active)
            {
                Tof_ZoneRange(n, TOF_FRONT_ZONE_LEDS, TOF_REAR_ZONE_LEDS,
                              front_at0, 1U, &first, &count);
                for (j=0;j<count;j++)
                    WS2812_SetPixel(strip, (uint16_t)(first+j),
                                    front_rgb[0], front_rgb[1], front_rgb[2]);
            }
            if (rear_active)
            {
                Tof_ZoneRange(n, TOF_FRONT_ZONE_LEDS, TOF_REAR_ZONE_LEDS,
                              front_at0, 0U, &first, &count);
                for (j=0;j<count;j++)
                    WS2812_SetPixel(strip, (uint16_t)(first+j),
                                    rear_rgb[0], rear_rgb[1], rear_rgb[2]);
            }
        }
        /* At most six separated markers in the middle, outside ToF. */
        if (code && code<=6U && WS2812_GetLedCount(strip)>=30U) {
            unsigned j;
            for (j=0;j<code;j++) {
                uint16_t k=(uint16_t)(15U-code+2U*j);
                WS2812_SetPixel(strip,k,200,200,200);
            }
        }
#endif
        WS2812_Show(strip);
    }
    if (repeats > 0U) repeats--;
}
