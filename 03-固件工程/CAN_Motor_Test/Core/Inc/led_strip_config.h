#ifndef __LED_STRIP_CONFIG_H__
#define __LED_STRIP_CONFIG_H__

/* External WS2812 strip on PE09 / TIM1_CH1 (same wiring used by the
 * battery-ws2812-demo).  Change LED_STRIP_NUM to the real number of LEDs. */
#define LED_STRIP_NUM                 33U
#define LED_STRIP_BRIGHTNESS_PERCENT  30U

/* TIM1 clock: APB2 = 120 MHz, timer clock x2 = 240 MHz. */
#define LED_STRIP_TIM_CLK_HZ          240000000UL

#endif /* __LED_STRIP_CONFIG_H__ */
