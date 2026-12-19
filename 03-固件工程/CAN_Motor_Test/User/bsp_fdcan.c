/**
  ******************************************************************************
  * @file    bsp_fdcan.c
  * @brief   Classic CAN 1 Mbps driver for the DM-MC02 board (FDCAN1/FDCAN2).
  *
  * Board mapping (DM-MC02):
  *   FDCAN1  PD0/PD1   -> "CAN1" connector -> right leg
  *   FDCAN2  PB5/PB6   -> "CAN2" connector -> left leg
  *
  * Receive is interrupt driven (Rx FIFO0).  Every valid standard frame is
  * handed to the motor test layer, which decides whether it is a DM motor
  * feedback frame or a register-read answer.
  ******************************************************************************
  */
#include "bsp_fdcan.h"
#include "motor_test.h"

static void can_filter_config(FDCAN_HandleTypeDef *hfdcan)
{
  FDCAN_FilterTypeDef filter = {0};

  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 0;
  filter.FilterType = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = 0x00000000U;
  filter.FilterID2 = 0x00000000U;   /* mask 0 -> accept every standard ID */

  if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK)
  {
    Error_Handler();
  }

  /* Reject non-matching IDs and every remote frame. */
  if (HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE,
                                   FDCAN_REJECT_REMOTE) != HAL_OK)
  {
    Error_Handler();
  }
}

void bsp_can_init(void)
{
  can_filter_config(&hfdcan1);
  can_filter_config(&hfdcan2);

  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
  {
    Error_Handler();
  }
}

uint8_t can_send(hcan_t *hcan, uint16_t id, const uint8_t *data, uint8_t len)
{
  FDCAN_TxHeaderTypeDef tx;

  if (len > 8U)
  {
    len = 8U;
  }
  if (HAL_FDCAN_GetTxFifoFreeLevel(hcan) == 0U)
  {
    return 1U;
  }

  tx.Identifier = id;
  tx.IdType = FDCAN_STANDARD_ID;
  tx.TxFrameType = FDCAN_DATA_FRAME;
  tx.DataLength = len;                 /* 0..8 for classic CAN */
  tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx.BitRateSwitch = FDCAN_BRS_OFF;
  tx.FDFormat = FDCAN_CLASSIC_CAN;
  tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  tx.MessageMarker = 0U;

  if (HAL_FDCAN_AddMessageToTxFifoQ(hcan, &tx, (uint8_t *)data) != HAL_OK)
  {
    return 2U;
  }
  return 0U;
}

uint8_t can_read(hcan_t *hcan, uint16_t *id, uint8_t *data, uint8_t *len)
{
  FDCAN_RxHeaderTypeDef rx;

  if (HAL_FDCAN_GetRxFifoFillLevel(hcan, FDCAN_RX_FIFO0) == 0U)
  {
    return 1U;
  }

  if (HAL_FDCAN_GetRxMessage(hcan, FDCAN_RX_FIFO0, &rx, data) != HAL_OK)
  {
    return 2U;
  }

  *id = (uint16_t)rx.Identifier;
  *len = (rx.DataLength <= 8U) ? (uint8_t)rx.DataLength : 8U;
  return 0U;
}

void can_get_bus_status(hcan_t *hcan,
                        uint8_t *lec,
                        uint8_t *bus_off,
                        uint8_t *err_passive,
                        uint16_t *tx_err,
                        uint16_t *rx_err)
{
  FDCAN_ProtocolStatusTypeDef ps;
  FDCAN_ErrorCountersTypeDef ec;

  *lec = 0U;
  *bus_off = 0U;
  *err_passive = 0U;
  *tx_err = 0U;
  *rx_err = 0U;

  if (HAL_FDCAN_GetProtocolStatus(hcan, &ps) == HAL_OK)
  {
    *lec = (uint8_t)ps.LastErrorCode;
    *bus_off = (uint8_t)(ps.BusOff != 0U);
    *err_passive = (uint8_t)(ps.ErrorPassive != 0U);
  }
  if (HAL_FDCAN_GetErrorCounters(hcan, &ec) == HAL_OK)
  {
    *tx_err = (uint16_t)ec.TxErrorCnt;
    *rx_err = (uint16_t)ec.RxErrorCnt;
  }
}

/**
  * @brief  Rx FIFO0 interrupt callback.  Drain the FIFO completely so a
  *         burst of six feedback frames can never overflow it.
  */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  FDCAN_RxHeaderTypeDef rx;
  uint8_t data[8];
  uint8_t bus;

  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
  {
    return;
  }

  bus = (hfdcan == &hfdcan1) ? 1U : 2U;

  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
  {
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx, data) != HAL_OK)
    {
      break;
    }
    if (rx.IdType != FDCAN_STANDARD_ID)
    {
      continue;
    }
    dm_test_on_frame(bus,
                     (uint16_t)rx.Identifier,
                     data,
                     (rx.DataLength <= 8U) ? (uint8_t)rx.DataLength : 8U);
  }
}
