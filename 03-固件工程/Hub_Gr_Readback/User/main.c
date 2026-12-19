/* DM-MC02 read-only 0x14 Gr probe. No motor or control library linked. */
#include "main.h"
#include "fdcan.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

void SystemClock_Config(void);

static void start_bus(FDCAN_HandleTypeDef *h)
{
    FDCAN_FilterTypeDef f={0};
    f.IdType=FDCAN_STANDARD_ID;
    f.FilterType=FDCAN_FILTER_MASK;
    f.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID2=0x7ff;
    SET_BIT(h->Instance->CCCR,FDCAN_CCCR_DAR);
    if (HAL_FDCAN_ConfigFilter(h,&f)!=HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(h,FDCAN_REJECT,FDCAN_REJECT,
            FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE)!=HAL_OK ||
        HAL_FDCAN_Start(h)!=HAL_OK) Error_Handler();
}

static void request_gr(FDCAN_HandleTypeDef *h)
{
    FDCAN_TxHeaderTypeDef tx={0};
    uint8_t data[8]={1,0,0x33,0x14};
    if (h->Instance->PSR & FDCAN_PSR_BO) {
        CLEAR_BIT(h->Instance->CCCR,FDCAN_CCCR_INIT);
        return;
    }
    if (h->Instance->TXBRP) return;
    tx.Identifier=0x7ff;
    tx.IdType=FDCAN_STANDARD_ID;
    tx.TxFrameType=FDCAN_DATA_FRAME;
    tx.DataLength=FDCAN_DLC_BYTES_4;
    (void)HAL_FDCAN_AddMessageToTxFifoQ(h,&tx,data);
}

static void report_gr(FDCAN_HandleTypeDef *h,const char *label)
{
    FDCAN_RxHeaderTypeDef rx;
    uint8_t data[64];
    unsigned n=HAL_FDCAN_GetRxFifoFillLevel(h,FDCAN_RX_FIFO0);
    while (n-->0) {
        float gr;
        uint32_t bits;
        if (HAL_FDCAN_GetRxMessage(h,FDCAN_RX_FIFO0,&rx,data)!=HAL_OK) break;
        if (rx.Identifier || rx.IdType!=FDCAN_STANDARD_ID ||
            rx.RxFrameType!=FDCAN_DATA_FRAME || rx.DataLength!=FDCAN_DLC_BYTES_8 ||
            data[0]!=1 || data[1] || data[2]!=0x33 || data[3]!=0x14) continue;
        memcpy(&gr,data+4,4);
        memcpy(&bits,data+4,4);
        printf(" %s=0x%08lX Gr1e5=%ld",label,(unsigned long)bits,
               (gr>0.f && gr<1000.f)?(long)(gr*100000.f+0.5f):-1L);
        return;
    }
    printf(" %s=WAIT",label);
}

int main(void)
{
    SCB_EnableICache();
    HAL_Init();
    SystemClock_Config();
    MX_USART1_UART_Init();
    MX_FDCAN1_Init();
    MX_FDCAN2_Init();
    start_bus(&hfdcan1);
    start_bus(&hfdcan2);
    for (;;) {
        request_gr(&hfdcan2);
        request_gr(&hfdcan1);
        HAL_Delay(25);
        printf("GR_READ_ONLY ms=%lu",(unsigned long)HAL_GetTick());
        report_gr(&hfdcan2,"LW_CAN2");
        report_gr(&hfdcan1,"RW_CAN1");
        printf("\r\n");
        HAL_Delay(225);
    }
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
