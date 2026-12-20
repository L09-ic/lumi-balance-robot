/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : DM-MC02 power-enable + UART7 / USART10 monitor
  ******************************************************************************
  * Purpose: switch on the board's external 5 V outputs and forward whatever the
  * two laser rangefinder modules (TinyF / MINIF, 115200 8N1, ASCII) send on
  * UART7 and USART10 to USART1 so it can be watched on the PC.
  *
  * Power enables (from CtrBoard-H7 schematic sheet 1/3):
  *   PC13 -> Power_OUT2_EN   (controlled output 2)
  *   PC14 -> Power_OUT1_EN   (controlled output 1)
  *   PC15 -> Power_5V_EN     (5 V rail of the peripheral connectors)
  *
  * Serial console commands (single characters on USART1 / the DAPLink COM port):
  *   a = all power enables HIGH       0 = all power enables LOW
  *   2 = toggle OUT2 enable           1 = toggle OUT1 enable
  *   5 = toggle 5V enable             s = status
  *   r = reset byte counters          b = baud scan on UART7/USART10
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* USER CODE BEGIN 0 */
#define RING_SIZE 1024u

typedef struct
{
  volatile uint8_t  buf[RING_SIZE];
  volatile uint16_t head;
  volatile uint16_t tail;
  volatile uint32_t total;
  uint8_t byte;
  char    line[96];
  uint8_t len;
  uint8_t bad;
} PortCtx;

static PortCtx p_console;   /* USART1 */
static PortCtx p_u7;        /* UART7  */
static PortCtx p_u10;       /* USART10 */

static uint8_t pwr5 = 1u, pwr1 = 1u, pwr2 = 1u;

/* ---- console output (USART1, polled) ------------------------------------ */
static void u1_putc(uint8_t c)
{
  while ((USART1->ISR & USART_ISR_TXE_TXFNF) == 0u)
  {
  }
  USART1->TDR = c;
}

static void u1_puts(const char *s)
{
  while (*s != '\0')
  {
    u1_putc((uint8_t)*s++);
  }
}

static void u1_printf(const char *fmt, ...)
{
  char buf[200];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  u1_puts(buf);
}

/* ---- RX ring buffers ---------------------------------------------------- */
static void port_push(PortCtx *p, uint8_t c)
{
  uint16_t next = (uint16_t)((p->head + 1u) % RING_SIZE);
  if (next != p->tail)
  {
    p->buf[p->head] = c;
    p->head = next;
  }
  p->total++;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    port_push(&p_console, p_console.byte);
    HAL_UART_Receive_IT(&huart1, &p_console.byte, 1);
  }
  else if (huart->Instance == UART7)
  {
    port_push(&p_u7, p_u7.byte);
    HAL_UART_Receive_IT(&huart7, &p_u7.byte, 1);
  }
  else if (huart->Instance == USART10)
  {
    port_push(&p_u10, p_u10.byte);
    HAL_UART_Receive_IT(&huart10, &p_u10.byte, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  __HAL_UART_CLEAR_OREFLAG(huart);
  huart->ErrorCode = HAL_UART_ERROR_NONE;

  if (huart->Instance == USART1)
  {
    HAL_UART_Receive_IT(&huart1, &p_console.byte, 1);
  }
  else if (huart->Instance == UART7)
  {
    HAL_UART_Receive_IT(&huart7, &p_u7.byte, 1);
  }
  else if (huart->Instance == USART10)
  {
    HAL_UART_Receive_IT(&huart10, &p_u10.byte, 1);
  }
}

/* ---- power enables ------------------------------------------------------ */
static void power_init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  g.Pin   = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;   /* OUT2 / OUT1 / 5V EN */
  g.Mode  = GPIO_MODE_OUTPUT_PP;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &g);

  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, pwr2 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, pwr1 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, pwr5 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void power_apply(void)
{
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, pwr2 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, pwr1 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, pwr5 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void power_report(void)
{
  u1_printf("[pwr] PC15(Power_5V_EN)=%u  PC14(Power_OUT1_EN)=%u  PC13(Power_OUT2_EN)=%u\r\n",
            pwr5, pwr1, pwr2);
}

/* ---- line assembly / forwarding ----------------------------------------- */
static void emit_line(const char *tag, PortCtx *p)
{
  uint8_t i;

  if (p->len == 0u)
  {
    return;
  }

  u1_puts(tag);
  u1_puts("> ");
  if (p->bad != 0u)
  {
    for (i = 0; i < p->len; i++)
    {
      u1_printf("%02X ", (unsigned char)p->line[i]);
    }
  }
  else
  {
    for (i = 0; i < p->len; i++)
    {
      u1_putc((uint8_t)p->line[i]);
    }
  }
  u1_puts("\r\n");

  p->len = 0u;
  p->bad = 0u;
}

static void port_pump(PortCtx *p, const char *tag)
{
  uint8_t c;

  while (p->tail != p->head)
  {
    c = p->buf[p->tail];
    p->tail = (uint16_t)((p->tail + 1u) % RING_SIZE);

    if ((c == '\n') || (c == '\r'))
    {
      emit_line(tag, p);
    }
    else if (p->len < (uint8_t)(sizeof(p->line) - 1u))
    {
      if ((c < 0x20u) || (c > 0x7Eu))
      {
        p->bad = 1u;
      }
      p->line[p->len++] = (char)c;
    }
  }
}

/* ---- UART7 / USART10 reconfiguration (used by the baud scan) ------------ */
static void u7_set_baud(uint32_t baud)
{
  huart7.Init.BaudRate = baud;
  HAL_UART_Init(&huart7);
  HAL_UART_Receive_IT(&huart7, &p_u7.byte, 1);
}

static void u10_set_baud(uint32_t baud)
{
  huart10.Init.BaudRate = baud;
  HAL_UART_Init(&huart10);
  HAL_UART_Receive_IT(&huart10, &p_u10.byte, 1);
}

static void baud_scan(void)
{
  static const uint32_t bauds[] = {9600u, 38400u, 115200u, 460800u, 921600u};
  uint32_t before7, before10;
  uint32_t i;

  u1_puts("\r\n[scan] listening 2 s per baud rate on UART7 / USART10\r\n");
  for (i = 0u; i < (sizeof(bauds) / sizeof(bauds[0])); i++)
  {
    u7_set_baud(bauds[i]);
    u10_set_baud(bauds[i]);
    p_u7.tail = p_u7.head;
    p_u10.tail = p_u10.head;
    before7 = p_u7.total;
    before10 = p_u10.total;
    HAL_Delay(2000u);
    u1_printf("[scan] %6lu bps : UART7 +%lu bytes, USART10 +%lu bytes\r\n",
              (unsigned long)bauds[i],
              (unsigned long)(p_u7.total - before7),
              (unsigned long)(p_u10.total - before10));
  }
  u7_set_baud(115200u);
  u10_set_baud(115200u);
  u1_puts("[scan] back to 115200\r\n");
}

/* ---- console command handling ------------------------------------------- */
static void console_cmd(uint8_t c)
{
  switch (c)
  {
    case 'a':
      pwr5 = pwr1 = pwr2 = 1u;
      power_apply();
      u1_puts("\r\n[cmd] all enables HIGH\r\n");
      power_report();
      break;

    case '0':
      pwr5 = pwr1 = pwr2 = 0u;
      power_apply();
      u1_puts("\r\n[cmd] all enables LOW\r\n");
      power_report();
      break;

    case '5':
      pwr5 = (uint8_t)!pwr5;
      power_apply();
      u1_printf("\r\n[cmd] Power_5V_EN -> %u\r\n", pwr5);
      break;

    case '1':
      pwr1 = (uint8_t)!pwr1;
      power_apply();
      u1_printf("\r\n[cmd] Power_OUT1_EN -> %u\r\n", pwr1);
      break;

    case '2':
      pwr2 = (uint8_t)!pwr2;
      power_apply();
      u1_printf("\r\n[cmd] Power_OUT2_EN -> %u\r\n", pwr2);
      break;

    case 's':
      u1_puts("\r\n");
      power_report();
      u1_printf("[stat] UART7=%lu bytes, USART10=%lu bytes, console=%lu bytes\r\n",
                (unsigned long)p_u7.total, (unsigned long)p_u10.total,
                (unsigned long)p_console.total);
      break;

    case 'r':
      p_u7.total = 0u;
      p_u10.total = 0u;
      p_console.total = 0u;
      u1_puts("\r\n[cmd] counters cleared\r\n");
      break;

    case 'b':
      baud_scan();
      break;

    default:
      break;
  }
}

static void console_pump(void)
{
  uint8_t c;

  while (p_console.tail != p_console.head)
  {
    c = p_console.buf[p_console.tail];
    p_console.tail = (uint16_t)((p_console.tail + 1u) % RING_SIZE);
    console_cmd(c);
  }
}
/* USER CODE END 0 */

int main(void)
{
  uint32_t last_beat;

  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_UART7_Init();
  MX_USART10_UART_Init();

  power_init();

  HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
  HAL_NVIC_SetPriority(UART7_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(UART7_IRQn);
  HAL_NVIC_SetPriority(USART10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART10_IRQn);

  u1_puts("\r\n\r\n=== DM-MC02 power + UART7/USART10 monitor ===\r\n");
  u1_printf("UART7 PE7(RX)/PE8(TX)  USART10 PE2(RX)/PE3(TX)  both 115200 8N1\r\n");
  power_report();
  u1_puts("cmds: a=all on  0=all off  5=5V  1=OUT1  2=OUT2  s=status  r=reset  b=baud scan\r\n\r\n");

  HAL_UART_Receive_IT(&huart1, &p_console.byte, 1);
  HAL_UART_Receive_IT(&huart7, &p_u7.byte, 1);
  HAL_UART_Receive_IT(&huart10, &p_u10.byte, 1);

  last_beat = HAL_GetTick();

  while (1)
  {
    console_pump();
    port_pump(&p_u7, "U7");
    port_pump(&p_u10, "U10");

    if ((HAL_GetTick() - last_beat) >= 1000u)
    {
      last_beat = HAL_GetTick();
      u1_printf("[hb] u7=%lu u10=%lu\r\n",
                (unsigned long)p_u7.total, (unsigned long)p_u10.total);
    }
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}
