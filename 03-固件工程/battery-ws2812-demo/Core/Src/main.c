/**
  ******************************************************************************
  * @file    main.c
  * @brief   6S 锂电池电压采样 + WS2812 灯带显示电量 Demo
  ******************************************************************************
  * 硬件平台 : 达妙 DM-MC-Board02 (STM32H723VGT6)
  *
  * 功能：
  *   1. 使能开发板"对外 5V"输出 (PC15 = 1)，给舵机排针/灯带供电
  *   2. 通过板载电源电压采样电路 (PC04 / ADC1_INP4，100k:10k 分压) 采集电池电压
  *   3. 换算 6S 锂电池总电压、单节电压和剩余电量
  *   4. 用 WS2812 灯带 (数据脚 PE09 / TIM1_CH1 PWM+DMA) 显示电量条
  *   5. 通过 USART1 (PA9/PA10, 115200) 打印调试信息
  *
  * 接线：
  *   电池 6S  ->  板子 VCC_IN (XT30 / 电源输入)
  *   灯带 5V  ->  舵机排针 PE09 同一行的 5V
  *   灯带 DIN ->  舵机排针 PE09
  *   灯带 GND ->  舵机排针 PE09 同一行的 GND
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "gpio.h"
#include "tim.h"
#include "usart.h"

/* USER CODE BEGIN Includes */
#include "ws2812_strips.h"
#include "battery.h"
#include "battery_led.h"
#include "ambient_led.h"
#include "led_driver_test.h"
#include "led_rc.h"
#include "buzzer.h"
#include "debug.h"
#include "demo_config.h"
/* USER CODE END Includes */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  uint32_t t_sample;
  uint32_t t_led;
  uint32_t t_debug;
  uint32_t now;
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();      /* 内含 PC15=1：使能对外 5V */
  MX_DMA_Init();
  MX_ADC1_Init();      /* PC4 = ADC1_INP4，电池电压采样 */
  MX_TIM1_Init();      /* PE9  = TIM1_CH1，电量指示灯带 */
  MX_TIM2_Init();      /* PA00 = TIM2_CH1 / PA02 = TIM2_CH3，两条氛围灯 */
  MX_TIM6_Init();      /* TIM6 = 25kHz 软件 PWM 时基（PE13 LED 驱动） */
  LEDDriver_Init();    /* 尽早把 PE13 拉低并启动 PWM，上电不闪灯 */
#if (DEMO_BUZZER_ENABLE != 0)
  MX_TIM12_Init();     /* PB15 = TIM12_CH2，板载蜂鸣器 */
  Buzzer_Init();       /* 先关闭蜂鸣器 */
#endif
  MX_UART5_Init();     /* PD02 = UART5_RX，SBUS 接收机 */
  Debug_Init();        /* USART1 115200 */

  /* USER CODE BEGIN 2 */

#if (DEMO_BUZZER_ENABLE != 0)
  /* 上电启动音效（阻塞约 1.4s，参考穿越机飞控启动提示音） */
  Buzzer_PlayStartup();
#endif

  /* 等待对外 5V 建立：DCDC 软启动 + 灯带上电复位 */
  HAL_Delay(100);

  /* 灯带实例 + 电池采样 + 显示 */
  WS2812_StripsInit();
  Battery_Init();
  AmbientLED_Init();   /* 两条氛围灯亮蓝色 */
  BatteryLED_Init();   /* 电量灯自检后显示电量条 */

#if (DEMO_LED_STATIC_TEST != 0)
  /* 静态测试：只显示一次电量条，之后不再刷新任何灯带 */
  BatteryLED_Update();
#endif

  /* 大功率 LED 驱动：PE13，250Hz 软件 PWM
   * 正常模式 = SBUS VRA 通道控制亮度；调试模式 = 上电自检渐变 */
#if (LED_DRIVER_TEST_ENABLE != 0)
  LEDDriver_TestStart();
#else
  LEDRC_Init();      /* LEDDriver_Init 已在上面调用，这里只启动 SBUS */
#endif

  Debug_Print("\r\n");
  Debug_Print("=================================================\r\n");
  Debug_Print(" DM-MC-Board02  Battery + Ambient + RC LED Demo\r\n");
  Debug_Print(" 5V_EN : PC15=%s (ODR=%u IDR=%u)\r\n",
              (HAL_GPIO_ReadPin(GPIOC, POWER_5V_EN_Pin) == GPIO_PIN_SET) ? "HIGH" : "LOW",
              (unsigned)((GPIOC->ODR & POWER_5V_EN_Pin) != 0U),
              (unsigned)((GPIOC->IDR & POWER_5V_EN_Pin) != 0U));
  Debug_Print(" BAT   : PE09/TIM1_CH1, %u LEDs, %u%%\r\n",
              (unsigned)WS2812_GetLedCount(&g_strip_battery),
              (unsigned)BATTERY_LED_BRIGHTNESS);
  Debug_Print(" AMB   : PA00/PA02, 2 x %u LEDs, %u%%, blue\r\n",
              (unsigned)WS2812_GetLedCount(&g_strip_ambient1),
              (unsigned)AMBIENT_LED_BRIGHTNESS);
  Debug_Print(" LED   : PE13 software PWM %uHz, %s\r\n",
              (unsigned)LED_DRIVER_PWM_FREQ_HZ,
              (LED_DRIVER_ACTIVE_HIGH != 0) ? "active-high" : "active-low");
#if (LED_DRIVER_TEST_ENABLE != 0)
  Debug_Print(" LED   : self-test, fade x%u\r\n", (unsigned)LED_DRIVER_TEST_CYCLES);
#else
  Debug_Print(" RC    : SBUS PD02/UART5 100000 8E2, VRA=CH%u\r\n",
              (unsigned)SBUS_LED_CHANNEL);
#endif
#if (DEMO_BUZZER_ENABLE != 0)
  Debug_Print(" BUZZ : MLT-5020 PB15/TIM12_CH2, startup chime\r\n");
#endif
  Debug_Print(" VBAT  : PC04 (ADC1_INP4), divider 11:1, %uS\r\n", (unsigned)BATTERY_CELL_COUNT);
  Debug_Print(" UART  : PA9/PA10 @ %u 8N1\r\n", (unsigned)DEMO_DEBUG_UART_BAUD);
  Debug_Print("=================================================\r\n");

  t_sample = HAL_GetTick();
  t_led = t_sample;
  t_debug = t_sample;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    now = HAL_GetTick();

    /* 10ms 更新一次电池采样（滑动平均 + 电量估算） */
    if ((now - t_sample) >= BATTERY_SAMPLE_PERIOD_MS)
    {
      t_sample = now;
      Battery_Update();
    }

#if (DEMO_LED_STATIC_TEST == 0)
    /* 200ms 刷新一次电量灯带 */
    if ((now - t_led) >= LED_REFRESH_PERIOD_MS)
    {
      t_led = now;
      BatteryLED_Update();
    }

    /* 氛围灯：静态蓝色，只在初始化/改颜色时发送，无需周期刷新 */
#else
    (void)t_led;
#endif

    /* 大功率 LED：遥控 VRA 控制亮度（调试模式则推进自检渐变） */
#if (LED_DRIVER_TEST_ENABLE != 0)
    LEDDriver_Update();
#else
    LEDRC_Update();
#endif

    /* 1s 打印一次电压/电量，方便对比万用表校准 */
    if ((now - t_debug) >= DEBUG_PRINT_PERIOD_MS)
    {
      int32_t vbat;
      int32_t vcell;
      t_debug = now;
      vbat = (int32_t)Battery_GetVoltage_mV();
      vcell = (int32_t)Battery_GetCellVoltage_mV();
      Debug_Print("[BAT] %ld.%03ld V | %ld.%03ld V/cell | SoC %u%% | ADC %u | %s\r\n",
                  (long)(vbat / 1000), (long)(vbat % 1000),
                  (long)(vcell / 1000), (long)(vcell % 1000),
                  (unsigned)Battery_GetSOC(),
                  (unsigned)Battery_GetRaw(),
                  (Battery_IsValid() != 0U) ? "OK" : "NO_BAT");
      Debug_Print("[ERR] LED frame errors: BAT %lu | AMB1 %lu | AMB2 %lu\r\n",
                  (unsigned long)WS2812_GetErrorCount(&g_strip_battery),
                  (unsigned long)WS2812_GetErrorCount(&g_strip_ambient1),
                  (unsigned long)WS2812_GetErrorCount(&g_strip_ambient2));
#if (LED_DRIVER_TEST_ENABLE == 0)
      Debug_Print("[RC] VRA CH%u raw=%u duty=%u%% online=%u frames=%lu\r\n",
                  (unsigned)SBUS_LED_CHANNEL,
                  (unsigned)LEDRC_GetRaw(),
                  (unsigned)LEDRC_GetDuty(),
                  (unsigned)LEDRC_IsOnline(),
                  (unsigned long)LEDRC_GetFrames());
      Debug_Print("[RC] CH1..CH10: %u %u %u %u %u %u %u %u %u %u\r\n",
                  (unsigned)LEDRC_GetChannel(1U),  (unsigned)LEDRC_GetChannel(2U),
                  (unsigned)LEDRC_GetChannel(3U),  (unsigned)LEDRC_GetChannel(4U),
                  (unsigned)LEDRC_GetChannel(5U),  (unsigned)LEDRC_GetChannel(6U),
                  (unsigned)LEDRC_GetChannel(7U),  (unsigned)LEDRC_GetChannel(8U),
                  (unsigned)LEDRC_GetChannel(9U),  (unsigned)LEDRC_GetChannel(10U));
#endif
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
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
  RCC_OscInitStruct.PLL.PLLQ = 2;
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

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
