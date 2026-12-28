/* DM-MC02 Full_Function_Demo: R41 balance + motion + battery/LED/SBUS/buzzer
 * under FreeRTOS.
 *
 * Boot order (all before the scheduler):
 *   1. clocks + rails (PC15 external 5V on, PC13/PC14 24V outputs off)
 *   2. peripheral init (DMA, USART1/5, FDCAN1/2, ADC1, TIM1/2/6/12)
 *      plus UART7/USART10 for the front/rear TinyF laser range finders
 *   3. PE13 LED driver low, buzzer off, 5V settle
 *   4. three WS2812 strips + battery self-test animation
 *   5. IMU init/calibration (still ~0.2 s), watchdog-reset lock check
 *   6. motor_init(), startup chime, IWDG start
 *   7. create FreeRTOS tasks and start scheduler (500 Hz control via TIM15)
 */
#include "main.h"
#include "gpio.h"
#include "dma.h"
#include "usart.h"
#include "fdcan.h"
#include "adc.h"
#include "tim.h"
#include "sbus.h"
#include "stand.h"
#include "lights.h"
#include "battery.h"
#include "battery_led.h"
#include "ambient_led.h"
#include "led_driver_test.h"
#include "led_rc.h"
#include "buzzer.h"
#include "log.h"
#include "ctrl_tick.h"
#include "app_tasks.h"
#include "tof.h"
#include "demo_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>

void SystemClock_Config(void);
int watchdog_reset;

int main(void)
{
    GPIO_InitTypeDef rx = {0};

    watchdog_reset = (RCC->RSR & RCC_RSR_IWDG1RSTF) != 0;
    RCC->RSR |= RCC_RSR_RMVF;

    SCB_EnableICache();   /* DMA1 buffers live in AXI SRAM; D-cache stays off. */
    HAL_Init();           /* HAL 1 ms tick now comes from TIM7 (FreeRTOS owns SysTick). */
    SystemClock_Config();

    MX_GPIO_Init();       /* PC15 = external 5V on; PC13/14 = 24V outputs off */
    MX_DMA_Init();
    MX_USART1_UART_Init();

    /* Keep the optional stop input idle when no USB-TTL adapter is plugged in. */
    rx.Pin = GPIO_PIN_10;
    rx.Mode = GPIO_MODE_AF_PP;
    rx.Pull = GPIO_PULLUP;
    rx.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &rx);

    MX_UART5_Init();
    MX_UART7_Init();      /* PE7: TinyF front laser range finder */
    MX_USART10_Init();    /* PE2: TinyF rear laser range finder */
    Tof_Init();           /* start byte-wise IRQ reception for both sensors */
    MX_ADC1_Init();       /* PC04 = battery voltage, 11:1 divider */
    MX_TIM1_Init();       /* PE09 = battery WS2812 strip */
    MX_TIM2_Init();       /* PA00/PA02 = state/ambient WS2812 strips */
    MX_TIM6_Init();       /* PE13 high-power LED module software PWM (25 kHz tick) */
    LEDDriver_Init();     /* PE13 low immediately, TIM6 IRQ running */
    MX_TIM12_Init();      /* PB15 = MLT-5020 buzzer */
    Buzzer_Init();        /* silent until the startup chime */
    MX_FDCAN1_Init();
    MX_FDCAN2_Init();

    SBUS_Start();
    printf("\r\nFULL_FUNCTION_DEMO R36 | CH5 jump | R41 balance + motion + ToF | FreeRTOS | CH6 arm | DMA %p\r\n",
           SBUS_GetRxBuffer());
    printf("TOF: front=UART7/PE7 rear=USART10/PE2 115200 8N1; warning in all states except TRIPPED/STOP\r\n");
    if ((uint32_t)SBUS_GetRxBuffer() < 0x24000000U ||
        (uint32_t)SBUS_GetRxBuffer() >= 0x24050000U)
        Error_Handler();

    /* Wait for the external 5 V rail and the WS2812 strips to power up. */
    HAL_Delay(100);

    lights_init();
    AmbientLED_Init();    /* initial ambient blue; state indication overrides it */
    Battery_Init();
    BatteryLED_Init();    /* battery bar self-test animation (~1 s) */
#if (LED_DRIVER_TEST_ENABLE != 0)
    LEDDriver_TestStart();
#else
    LEDRC_Init();         /* VRA (CH9) -> PE13 brightness; SBUS already started */
#endif

    /* IMU calibration, watchdog lock, motor_init(), startup chime, IWDG. */
    stand_boot();

    /* FreeRTOS objects and tasks.  The 500 Hz control task is released by
     * TIM15; SysTick only serves the RTOS tick. */
    log_init();
    ctrl_tick_init();
    app_tasks_create();
    ctrl_tick_start();
    vTaskStartScheduler();

    Error_Handler();
    return 0;
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
  while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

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

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

