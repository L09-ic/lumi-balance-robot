#include "readback.h"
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

/* Purple ends identify this read-only image. Four groups of six pixels
   from DIN: LA LE RA RE. First pixel is a dark separator. */
void lights_show(const Reading *r,uint32_t now)
{
    static uint32_t last;
    unsigned i,j,n;
    if (now-last<40U) return;
    last=now;
    for (i=0;i<2;i++) {
        WS2812_SetAll(&side[i],160,0,255);
        for (n=0;n<4;n++) {
            float deg=r->delta[n]*57.29578f;
            float inward=(n%2)?-deg:deg;
            unsigned bars=(unsigned)((inward<0?-inward:inward)+0.5f);
            WS2812_SetPixel(&side[i],3+6*n,0,0,0);
            for (j=0;j<5;j++) {
                uint32_t rgb;
                if (r->unsafe) rgb=(now/200U)%2U?0xff0000:0;
                else if (!(r->valid&(1U<<n))) rgb=0xff5000;
                else if (j>=bars) rgb=0x000060;
                else rgb=inward>0?0x00ff00:0xff0000;
                WS2812_SetPixel(&side[i],4+6*n+j,rgb>>16,(rgb>>8)&255,rgb&255);
            }
        }
        WS2812_Show(&side[i]);
    }
}
