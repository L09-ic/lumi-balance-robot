/* Host stub for the minimal HAL surface used by Full_Function_Demo/User.
 * Mirrors 04-工具/stand_test/stm32h7xx_hal.h (R30 host replay), with no
 * hardware access. Compiled only by verify_full_state.py. */
#ifndef HOST_FULL_HAL_H
#define HOST_FULL_HAL_H
#include <stdint.h>
#include <stdlib.h>
#include <assert.h>

typedef int UART_HandleTypeDef, DMA_HandleTypeDef;

/* One fake register block shared by USART1 and DWT (the replay harness only
 * needs ISR/RDR/TDR for the '!' stop input and CYCCNT for the LATE guard). */
static struct { unsigned ISR, ICR, RDR, TDR, CYCCNT, RQR, CR1; } fake;

#define HAL_NVIC_SetPriority(...) ((void)0)
#define HAL_NVIC_EnableIRQ(...) ((void)0)
#define USART_RQR_RXFRQ 1
#define USART_CR1_RXNEIE_RXFNEIE 1
#define USART1 (&fake)
#define DWT (&fake)
#define USART_ISR_ORE 1
#define USART_ISR_FE 2
#define USART_ISR_NE 4
#define USART_ICR_ORECF 1
#define USART_ICR_FECF 2
#define USART_ICR_NECF 4
#define USART_ISR_RXNE_RXFNE 8
#define USART_ISR_TXE_TXFNF 16
#define SystemCoreClock 480000000
#define HAL_Delay(t) ((void)(t))
#define HAL_GPIO_WritePin(p, m, x) ((void)(p), (void)(m), (void)(x))

static uint32_t now_ms;
#define HAL_GetTick() now_ms
#endif /* HOST_FULL_HAL_H */
