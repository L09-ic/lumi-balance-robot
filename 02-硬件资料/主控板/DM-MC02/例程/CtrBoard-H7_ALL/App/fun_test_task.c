#include "fun_test_task.h"
#include "usart.h"
#include "main.h"
#include "cmsis_os.h"

#define LASER_RX_BUF_SIZE 64

static uint8_t laser7Rx[LASER_RX_BUF_SIZE];
static uint8_t laser10Rx[LASER_RX_BUF_SIZE];

void FunTest_Entry(void const *argument)
{
    (void)argument;
    HAL_UARTEx_ReceiveToIdle_IT(&huart7, laser7Rx, sizeof(laser7Rx));
    HAL_UARTEx_ReceiveToIdle_IT(&huart10, laser10Rx, sizeof(laser10Rx));

    for (;;)
    {
        osDelay(1000);
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart == &huart7)
    {
        HAL_UART_Transmit(&huart1, (uint8_t *)"U7:", 3, 0xFFFF);
        HAL_UART_Transmit(&huart1, laser7Rx, size, 0xFFFF);
        HAL_UART_Transmit(&huart1, (uint8_t *)"\r\n", 2, 0xFFFF);
        HAL_UARTEx_ReceiveToIdle_IT(&huart7, laser7Rx, sizeof(laser7Rx));
    }
    else if (huart == &huart10)
    {
        HAL_UART_Transmit(&huart1, (uint8_t *)"U10:", 4, 0xFFFF);
        HAL_UART_Transmit(&huart1, laser10Rx, size, 0xFFFF);
        HAL_UART_Transmit(&huart1, (uint8_t *)"\r\n", 2, 0xFFFF);
        HAL_UARTEx_ReceiveToIdle_IT(&huart10, laser10Rx, sizeof(laser10Rx));
    }
}
