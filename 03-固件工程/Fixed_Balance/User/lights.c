#include "lights.h"
#include "tim.h"
#include "ws2812.h"

#define PIXELS 30U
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

/* One solid color per state, identical on both strips. No switch overlays. */
void lights_show(LightState state,SwitchPos sw,uint32_t now)
{
    static uint32_t last;
    static int sent;
    static LightState previous;
    static const uint8_t rgb[][3]={
        {255,115,0}, {0,0,255}, {0,255,0}, {255,0,0}
    };
    unsigned i;
    (void)sw;
    if (sent && (now-last<4U || (state==previous && now-last<100U))) return;
    previous=state; last=now; sent=1;
    for (i=0;i<2;i++) {
        WS2812_SetAll(&side[i],rgb[state][0],rgb[state][1],rgb[state][2]);
        WS2812_Show(&side[i]);
    }
}
