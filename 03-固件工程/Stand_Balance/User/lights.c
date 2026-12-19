#include "lights.h"
#include "motor.h"
#include "tim.h"
#include "ws2812.h"
#include <string.h>

#define PIXELS 30U
#define TIPS 3U
#define BRIGHTNESS 18U
static WS2812_Strip_t side[2];
static uint8_t pixels[2][PIXELS*3];
static uint32_t pwm[2][WS2812_DMA_WORDS(PIXELS)];

void DMA1_Stream4_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_tim2_ch1); }
void DMA1_Stream5_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_tim2_ch3); }

void lights_init(void)
{
    MX_TIM2_Init();
    /* SBUS RX uses DMA1 stream 1 at priority 5. */
    HAL_NVIC_SetPriority(DMA1_Stream4_IRQn,7,0);
    HAL_NVIC_SetPriority(DMA1_Stream5_IRQn,7,0);
    HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
    WS2812_StripInit(&side[0],&htim2,TIM_CHANNEL_1,&hdma_tim2_ch1,
                     PIXELS,pixels[0],pwm[0],BRIGHTNESS);
    WS2812_StripInit(&side[1],&htim2,TIM_CHANNEL_3,&hdma_tim2_ch3,
                     PIXELS,pixels[1],pwm[1],BRIGHTNESS);
}

/* 0xRRGGBB before scaling. Tips show the switch even when a check blocks arming. */
static uint32_t body_color(LightState state,uint32_t now)
{
    int bright=(now/250U)%2U==0;
    switch (state) {
        case LED_CAL:      return imu_diag.waiting?0x8000c0:0x000060;
        case LED_BOOT:     return 0xffffff;
        case LED_NO_RC:    return bright?0x0000ff:0;
        case LED_FEEDBACK: return bright?0xff5000:0;
        case LED_CONFIG:   return 0xff5000;
        case LED_POSE:     return 0xc000ff;
        case LED_LOW:      return 0x0000ff;
        case LED_HUB_READY:
        case LED_READY:    return 0x00ffff;
        case LED_STARTING: return 0xffff00;
        case LED_HOLD:     return 0x00ff00;
        case LED_IMU:      return 0xff0000;
        case LED_STOP:     return bright?0xff0000:0;
        default:           return 0xff0000;
    }
}

static uint32_t config_color(int i,uint32_t now)
{
    const char *problem=motor_problem(i,now,0);
    if (!problem) return 0x00ff00;
    if (!strcmp(problem,"TIMEOUT")) return 0xffffff;
    if (!strcmp(problem,"VERSION")) return 0xc000ff;
    if (!strcmp(problem,"MODE")) return 0xffff00;
    if (!strcmp(problem,"RANGE")) return 0x0000ff;
    if (!strcmp(problem,"FEEDBACK") && i%3==2 && hubs_pending()) return 0x00ffff;
    return 0xff0000;
}

void lights_show(LightState state,SwitchPos sw,uint32_t now)
{
    static const uint32_t tip_color[]={0,0x0000ff,0xc000ff,0xffffff};
    static uint32_t last;
    static int sent;
    uint32_t body,tip;
    unsigned i,j;
    if (sent && now-last<20U) return;
    sent=1; last=now;
    body=body_color(state,now);
    tip=tip_color[sw];
    for (i=0;i<2;i++) {
        WS2812_SetAll(&side[i],body>>16,(body>>8)&255,body&255);
        if (state==LED_IMU || (state==LED_CAL && imu_diag.waiting)) {
            unsigned code=state==LED_IMU?imu_diag.fault:imu_diag.waiting;
            for (j=0;j<code && j<8;j++)
                WS2812_SetPixel(&side[i],TIPS+1+3*j,255,255,255);
        } else if (state==LED_CAL) {
            unsigned half=PIXELS/2-TIPS;
            unsigned fill=(imu_diag.stable*half+CAL_SAMPLES-1)/CAL_SAMPLES;
            for (j=0;j<fill && j<half;j++) {
                WS2812_SetPixel(&side[i],PIXELS/2-1-j,255,255,255);
                WS2812_SetPixel(&side[i],PIXELS/2+j,255,255,255);
            }
        } else if (state==LED_FEEDBACK || state==LED_CONFIG || state==LED_HUB_READY) {
            /* From DIN: LA LE LW RA RE RW. Dividers show the state. */
            static const uint32_t colors[]={0x00ff00,0x0000ff,0xc000ff,0xff0000};
            for (j=0;j<N;j++) {
                uint32_t rgb;
                if (state==LED_CONFIG) rgb=config_color(j,now);
                else if (state==LED_HUB_READY) rgb=j%3==2?0x0000ff:body;
                else rgb=colors[motor_missing(j,now,0)];
                WS2812_SetPixel(&side[i],TIPS+4*j+1,rgb>>16,(rgb>>8)&255,rgb&255);
                WS2812_SetPixel(&side[i],TIPS+4*j+2,rgb>>16,(rgb>>8)&255,rgb&255);
            }
        }
        for (j=0;j<TIPS;j++) {
            WS2812_SetPixel(&side[i],j,tip>>16,(tip>>8)&255,tip&255);
            WS2812_SetPixel(&side[i],PIXELS-1-j,tip>>16,(tip>>8)&255,tip&255);
        }
        /* Queue a single asynchronous frame. Never wait for DMA in the control loop. */
        WS2812_Show(&side[i]);
    }
}
