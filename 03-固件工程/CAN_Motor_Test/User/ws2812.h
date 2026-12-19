#ifndef __WS2812_H__
#define __WS2812_H__

#include "main.h"

/* One WS2812 on the DM-MC02 board (SPI6_MOSI, PA7). */
void ws2812_init(void);
void ws2812_set(uint8_t r, uint8_t g, uint8_t b);

#endif /* __WS2812_H__ */
