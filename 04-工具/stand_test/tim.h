/* Only replace the TIM/DMA peripherals. Compile the real GRB encoder. */
#include "stm32h7xx_hal.h"
typedef struct { unsigned Instance, Channel; } TIM_HandleTypeDef;
static TIM_HandleTypeDef htim2={2,0};
static DMA_HandleTypeDef hdma_tim2_ch1,hdma_tim2_ch3;
#define TIM_CHANNEL_1 1U
#define TIM_CHANNEL_2 2U
#define TIM_CHANNEL_3 3U
#define TIM_CHANNEL_4 4U
#define HAL_TIM_ACTIVE_CHANNEL_1 1U
#define HAL_TIM_ACTIVE_CHANNEL_2 2U
#define HAL_TIM_ACTIVE_CHANNEL_3 3U
#define HAL_TIM_ACTIVE_CHANNEL_4 4U
#define TIM_FLAG_CC1 1U
#define TIM_FLAG_CC2 2U
#define TIM_FLAG_CC3 3U
#define TIM_FLAG_CC4 4U
#define MX_TIM2_Init() ((void)0)
#define HAL_DMA_IRQHandler(x) ((void)(x))
#define __DSB() ((void)0)
#define __HAL_TIM_SET_COMPARE(...) ((void)0)
#define __HAL_TIM_CLEAR_FLAG(t,f) ((void)(f))
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *timer);
static int HAL_TIM_PWM_Start_DMA(TIM_HandleTypeDef *timer, unsigned channel,
                                 uint32_t *words, uint16_t count)
{
    assert(timer==&htim2 && (channel==1 || channel==3));
    assert(count==721 && words[720]==0);
    for (int i=0;i<720;i++) assert(words[i]==96 || words[i]==192);
    timer->Channel=channel;
    HAL_TIM_PWM_PulseFinishedCallback(timer);
    return HAL_OK;
}
