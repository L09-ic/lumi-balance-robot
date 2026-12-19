/**
  ******************************************************************************
  * @file    debug.c
  * @brief   调试串口打印 (USART1)
  ******************************************************************************
  */
#include "debug.h"
#include "demo_config.h"

#if (DEMO_DEBUG_UART != 0)

#include "usart.h"
#include <stdarg.h>
#include <stdio.h>

/** 打印缓存，长度够放一行电池信息即可 */
static char s_print_buf[128];

void Debug_Init(void)
{
  MX_USART1_UART_Init();
}

void Debug_Print(const char *fmt, ...)
{
  va_list ap;
  int len;

  if (fmt == NULL)
  {
    return;
  }

  va_start(ap, fmt);
  len = vsnprintf(s_print_buf, sizeof(s_print_buf), fmt, ap);
  va_end(ap);

  if (len <= 0)
  {
    return;
  }
  if (len > (int)sizeof(s_print_buf) - 1)
  {
    len = (int)sizeof(s_print_buf) - 1;
  }

  (void)HAL_UART_Transmit(&huart1, (uint8_t *)s_print_buf, (uint16_t)len, 20U);
}

#else  /* DEMO_DEBUG_UART == 0 */

void Debug_Init(void)
{
}

void Debug_Print(const char *fmt, ...)
{
  (void)fmt;
}

#endif /* DEMO_DEBUG_UART */
