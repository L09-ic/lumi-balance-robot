#ifndef TEST_HAL_H
#define TEST_HAL_H
#include <stdint.h>
#include <stdlib.h>
#include <assert.h>
typedef int UART_HandleTypeDef, DMA_HandleTypeDef;
static struct {unsigned ISR,ICR,RDR,TDR,CYCCNT,RQR,CR1;} fake;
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
#define HAL_Delay(t) ((void)0)
#define HAL_GPIO_WritePin(p,m,x) ((void)0)
static uint32_t now_ms;
#define HAL_GetTick() now_ms
#endif
