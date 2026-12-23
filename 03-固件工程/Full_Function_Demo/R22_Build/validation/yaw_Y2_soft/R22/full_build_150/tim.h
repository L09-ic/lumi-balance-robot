/* lights.c only needs the two timer init hooks; WS2812 DMA/PWM is stubbed. */
#ifndef HOST_FULL_TIM_H
#define HOST_FULL_TIM_H
#define MX_TIM1_Init() ((void)0)
#define MX_TIM2_Init() ((void)0)
#endif /* HOST_FULL_TIM_H */
