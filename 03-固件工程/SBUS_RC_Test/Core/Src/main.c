/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : DM-MC02 SBUS 遥控器通道测试
  ******************************************************************************
  * 功能：
  *   1. 打开对外 5V（PC15），给板载 SBUS 口的接收机供电
  *   2. UART5（PD02）按 SBUS 参数收帧：100000 bps / 8 数据位 / 偶校验 / 2 停止位
  *   3. 解析出 CH1~CH16（本工程显示 CH1~CH10）和中位/极值/标志位
  *   4. 通过 USART1（PA9 TX / PA10 RX，115200 8N1）实时回传每个通道的数据
  *
  * 注意：
  *   - 24V 可控输出（PC13/PC14）本程序【故意不打开】，电机不会带电，安全
  *   - 只插 USB 时对外 5V 不输出（USB 不经过 U10 DCDC），接收机会没有电，
  *     这时串口会打印 NO-SIG 提示，属于正常现象，接上电池/24V 即可
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "gpio.h"
#include "usart.h"

/* USER CODE BEGIN Includes */
#include "sbus.h"
#include "sbus_report.h"
/* USER CODE END Includes */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* 开 I-Cache 提高取指效率。
   * D-Cache 故意不开：UART5 的 DMA 接收缓冲在 AXI SRAM，不开 D-Cache 就不需要
   * 做 cache 维护，最省事也最不会出错（和本工作区其它 demo 保持一致）。 */
  SCB_EnableICache();

  HAL_Init();

  /* 480 MHz：HSE 24MHz -> PLL1(M=2,N=40,P=1) */
  SystemClock_Config();

  /* 外设初始化 */
  MX_GPIO_Init();          /* PC15=1（对外 5V），PC13/PC14=0（24V 关） */
  MX_DMA_Init();
  MX_USART1_UART_Init();   /* 调试串口 115200 8N1 */
  MX_UART5_Init();         /* SBUS 100000 8E2 */

  /* 先把接收开起来，接收机上电后立刻就能收到 */
  SBUS_Start();

  /* 等对外 5V 和接收机稳定，再打印启动信息 */
  HAL_Delay(100U);
  Report_Banner();

  while (1)
  {
    /* 超时判断 + 异常情况下重启接收 */
    SBUS_Poll();

    /* 按周期把通道数据打印到串口（内部自己管理各种打印周期） */
    Report_Tick();

    HAL_Delay(1U);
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

  /** Supply configuration update enable */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** 时钟源：HSE 24 MHz -> SYSCLK 480 MHz */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM       = 2;
  RCC_OscInitStruct.PLL.PLLN       = 40;
  RCC_OscInitStruct.PLL.PLLP       = 1;
  RCC_OscInitStruct.PLL.PLLQ       = 2;
  RCC_OscInitStruct.PLL.PLLR       = 2;
  RCC_OscInitStruct.PLL.PLLRGE     = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL  = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN   = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** AHB 240 MHz，APB1~4 都是 /2 = 120 MHz
   *  （UART5 用 APB1 的 120 MHz，100000 bps 正好整除，误差 0%） */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2
                              | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource  = RCC_SYSCLKSOURCE_PLLCLK;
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
