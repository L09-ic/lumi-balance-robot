#include "log.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include <string.h>

#define LOG_RING_SIZE   16384U
#define LOG_RING_MASK   (LOG_RING_SIZE - 1U)

static uint8_t s_ring[LOG_RING_SIZE];
static volatile uint32_t s_head;     /* consumer (telemetry task) */
static volatile uint32_t s_tail;     /* producer (control task) */
static SemaphoreHandle_t s_wake;
static volatile uint32_t s_dropped;

void log_init(void)
{
    s_head = 0U;
    s_tail = 0U;
    s_dropped = 0U;
    s_wake = xSemaphoreCreateBinary();
    if (s_wake == NULL)
    {
        Error_Handler();
    }
}

uint32_t log_free(void)
{
    uint32_t used = s_tail - s_head;
    return (used >= (LOG_RING_SIZE - 1U)) ? 0U : ((LOG_RING_SIZE - 1U) - used);
}

uint32_t log_dropped(void)
{
    return s_dropped;
}

void log_write(const char *text)
{
    size_t len;
    uint32_t tail;
    uint32_t i;

    if (text == NULL)
    {
        return;
    }
    len = strlen(text);
    if (len == 0U)
    {
        return;
    }
    if ((uint32_t)len + 1U > log_free())
    {
        s_dropped++;
        return;
    }

    tail = s_tail;
    for (i = 0U; i < (uint32_t)len; i++)
    {
        s_ring[(tail + i) & LOG_RING_MASK] = (uint8_t)text[i];
    }
    __DMB();
    s_tail = tail + (uint32_t)len;
    __DMB();
    (void)xSemaphoreGive(s_wake);
}

void log_task(void *arg)
{
    (void)arg;
    for (;;)
    {
        (void)xSemaphoreTake(s_wake, portMAX_DELAY);
        while (s_head != s_tail)
        {
            if ((USART1->ISR & USART_ISR_TXE_TXFNF) != 0U)
            {
                USART1->TDR = s_ring[s_head & LOG_RING_MASK];
                __DMB();
                s_head++;
            }
        }
    }
}
