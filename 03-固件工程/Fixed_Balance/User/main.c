/* DM-MC02: CAN_Motor_Test clock tree, SBUS_RC_Test DMA + UART. */
#include "main.h"
#include "fdcan.h"
#include "usart.h"
#include "dma.h"
#include "sbus.h"
#include "stand.h"
#include <stdio.h>

void SystemClock_Config(void);
static void rails_init(void)
{
    GPIO_InitTypeDef gpio={0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
    GPIOC->BSRR=GPIO_PIN_15;
    gpio.Pin=GPIO_PIN_15; /* External 5 V only. Motor power is manual. */
    gpio.Mode=GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(GPIOC,&gpio);
}

int watchdog_reset;
int main(void)
{
    GPIO_InitTypeDef rx={0};
    watchdog_reset=(RCC->RSR & RCC_RSR_IWDG1RSTF)!=0;
    RCC->RSR|=RCC_RSR_RMVF;
    SCB_EnableICache(); /* DMA1 receives into AXI SRAM, D-cache off. */
    HAL_Init();
    SystemClock_Config();
    rails_init();
    MX_DMA_Init();
    MX_USART1_UART_Init();
    /* Keep optional stop input idle with the USB-TTL adapter unplugged. */
    rx.Pin=GPIO_PIN_10;
    rx.Mode=GPIO_MODE_AF_PP;
    rx.Pull=GPIO_PULLUP;
    rx.Alternate=GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA,&rx);
    MX_UART5_Init();
    MX_FDCAN1_Init();
    MX_FDCAN2_Init();
#if defined(FIXED_R42)
    printf("\r\nFIXED 120 mm | CH6 FAST R42 | LAUNCH SYNC | EVENT 15mm | IDLE Z BIAS | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R41)
    printf("\r\nFIXED 120 mm | CH6 FAST R41 | EVENT 15mm | IDLE Z BIAS | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R40)
    printf("\r\nFIXED 120 mm | CH6 FAST R40 | IDLE Z BIAS | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R39)
    printf("\r\nFIXED 120 mm | CH6 FAST R39 | START 16ms + TAIL 2ms | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R38)
    printf("\r\nFIXED 120 mm | CH6 FAST R38 | PITCH TREND 2ms | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R37)
    printf("\r\nFIXED 120 mm | CH6 FAST R37 | PAIR ASSIST 2ms | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R36)
    printf("\r\nFIXED 120 mm | CH6 FAST R36 | WHEEL BREAKAWAY 2ms | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R35)
    printf("\r\nFIXED 120 mm | CH6 FAST R35 | R33 TORQUE TRACE 2ms | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R34)
    printf("\r\nFIXED 120 mm | CH6 FAST R34 | SPEED SCHEDULED LOAD | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R33)
    printf("\r\nFIXED 120 mm | CH6 FAST R33 | ASSIST SHARE 0.27 | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R32)
    printf("\r\nFIXED 120 mm | CH6 FAST R32 | LOW SPEED HOLD | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R31)
    printf("\r\nFIXED 120 mm | CH6 FAST R31 | WHEEL SYNC | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R30)
    printf("\r\nFIXED 120 mm | CH6 FAST R30 | STATION KEEPING | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R29)
    printf("\r\nFIXED 120 mm | CH6 FAST R29 | LOW SPEED FEEDBACK | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R28)
    printf("\r\nFIXED 120 mm | CH6 FAST R28 | POSITION RECOVERY | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R27)
    printf("\r\nFIXED 120 mm | CH6 FAST R27 | SMOOTH ASSIST | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R17) && defined(FIXED_R26)
    printf("\r\nFIXED 120 mm | CH6 FAST R26 | LQR 0.85 | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R17) && defined(FIXED_R25)
    printf("\r\nFIXED 120 mm | CH6 FAST R25 | WHEEL TORQUE LP | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R17) && defined(FIXED_R24)
    printf("\r\nFIXED 120 mm | CH6 FAST R24 | LQR SPEED DEADBAND | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R17) && defined(FIXED_R23)
    printf("\r\nFIXED 120 mm | CH6 FAST R23 | LOWER BOTH-STUCK BOOST | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R17) && defined(FIXED_R22)
    printf("\r\nFIXED 120 mm | CH6 FAST R22 | LEFT BIAS + STALL + BOTH-STUCK BOOST | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R17) && defined(FIXED_R21)
    printf("\r\nFIXED 120 mm | CH6 FAST R21 | LEFT BIAS + STRONGER STALL BOOST | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R17) && defined(FIXED_R20)
    printf("\r\nFIXED 120 mm | CH6 FAST R20 | LEFT BIAS + STALL BOOST | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R17) && defined(FIXED_R19)
    printf("\r\nFIXED 120 mm | CH6 FAST R19 | LEFT BIAS WIDER COMP/TRIM | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R17) && defined(FIXED_R18)
    printf("\r\nFIXED 120 mm | CH6 FAST R18 | LEFT BIAS NO COMP/TRIM | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R17)
    printf("\r\nFIXED 120 mm | CH6 FAST R17 | LEFT BIAS | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R16)
    printf("\r\nFIXED 120 mm | CH6 FAST R16 | LEFT BIAS | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R15)
    printf("\r\nFIXED 120 mm | CH6 FAST R15 | LEFT BIAS | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R14)
    printf("\r\nFIXED 120 mm | CH6 FAST R14 | LEFT BIAS | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#elif defined(FIXED_R13)
    printf("\r\nFIXED 120 mm | CH6 FAST R13 | LEFT BIAS | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#else
    printf("\r\nFIXED 120 mm | CH6 FAST R12 | MANUAL MOTOR POWER | DMA %p\r\n", SBUS_GetRxBuffer());
#endif
    if ((uint32_t)SBUS_GetRxBuffer() < 0x24000000U ||
        (uint32_t)SBUS_GetRxBuffer() >= 0x24050000U) Error_Handler();
    SBUS_Start();
    stand_run();
    Error_Handler();
}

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
  RCC_OscInitStruct.PLL.PLLQ = 6;      /* 80 MHz FDCAN kernel clock */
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

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif /* USE_FULL_ASSERT */
