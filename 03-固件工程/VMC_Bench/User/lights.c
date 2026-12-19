#include "bench.h"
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

void lights_show(Stage stage,Switch sw,unsigned code,uint32_t now)
{
    static const uint32_t colors[]={
        0x0000ff,0xff5000,0xc000ff,0x0000ff,0x00ffff,
        0xffff00,0x00ff00,0xffff00,0x000060,0xff0000};
    static const uint32_t tips[]={0,0x0000ff,0xc000ff,0xffffff};
    static uint32_t last;
    uint32_t body=colors[stage],tip=tips[sw];
    unsigned i,j;
    if (now-last<20U) return;
    last=now;
    if (stage==WAIT_RC && now/250U%2) body=0;
    if (stage==FAULT && off_mask!=15 && now/160U%2) body=0;
    for (i=0;i<2;i++) {
        WS2812_SetAll(&side[i],body>>16,(body>>8)&255,body&255);
        for (j=0;j<TIPS;j++) {
            WS2812_SetPixel(&side[i],j,tip>>16,(tip>>8)&255,tip&255);
            WS2812_SetPixel(&side[i],PIXELS-1-j,tip>>16,(tip>>8)&255,tip&255);
        }
        if (stage==FAULT) {
            for (j=0;j<code && j<9;j++)
                WS2812_SetPixel(&side[i],5+2*j,255,255,255);
        }
        if (stage==DONE || stage==RUN) {
            WS2812_SetPixel(&side[i],14,255,175,0);
            WS2812_SetPixel(&side[i],15,255,175,0);
            for (j=0;j<10;j++) {
                if (trial.peak[0]*1000>=j+0.5f) WS2812_SetPixel(&side[i],13-j,255,255,255);
                if (trial.peak[1]*1000>=j+0.5f) WS2812_SetPixel(&side[i],16+j,255,255,255);
            }
        }
        WS2812_Show(&side[i]);
    }
}
