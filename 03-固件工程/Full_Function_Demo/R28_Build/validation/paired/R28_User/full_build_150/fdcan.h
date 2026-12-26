/* Host FDCAN stub for Full_Function_Demo motor.c.  Same fake-FIFO approach as
 * 04-工具/stand_test/fdcan.h (R30 replay), with the FDCAN symbols motor.c now
 * mentions spelled out so the stub does not depend on macro-argument elision. */
#ifndef HOST_FULL_FDCAN_H
#define HOST_FULL_FDCAN_H
#include "main.h"

typedef struct { unsigned PSR, IR, CCCR, TXBRP; } Peripheral;
#define CLEAR_BIT(reg, bit) ((reg) &= ~(bit))
#define FDCAN_CCCR_INIT 1U
#define FDCAN_CCCR_DAR 2U
#define FDCAN_PSR_BO 1U
#define FDCAN_PSR_EP 2U
#define FDCAN_IR_RF0L 4U

typedef struct { Peripheral *Instance; } FDCAN_HandleTypeDef;
static Peripheral port[2];
static FDCAN_HandleTypeDef hfdcan1 = {port}, hfdcan2 = {port + 1};

typedef struct {
    unsigned Identifier, IdType, TxFrameType, RxFrameType, FDFormat, DataLength;
} FDCAN_TxHeaderTypeDef;
typedef FDCAN_TxHeaderTypeDef FDCAN_RxHeaderTypeDef;
typedef struct { int IdType, FilterType, FilterConfig; } FDCAN_FilterTypeDef;

#define HAL_OK 0
#define HAL_ERROR 1
#define FDCAN_STANDARD_ID 0
#define FDCAN_DATA_FRAME 0
#define FDCAN_CLASSIC_CAN 0
#define FDCAN_FILTER_MASK 0
#define FDCAN_FILTER_TO_RXFIFO0 0
#define FDCAN_REJECT 0
#define FDCAN_REJECT_REMOTE 0
#define FDCAN_RX_FIFO0 0

#define HAL_FDCAN_AbortTxRequest(h, t) (((void)(h)), ((t) = 0), 0)
#define HAL_FDCAN_ConfigFilter(h, f) (((void)(h)), ((void)(f)), 0)
#define HAL_FDCAN_ConfigGlobalFilter(...) 0
#define HAL_FDCAN_Start(h) (((void)(h)), 0)
#define HAL_FDCAN_GetRxFifoFillLevel(h, f) (((void)(h)), ((void)(f)), 0)
#define HAL_FDCAN_GetRxMessage(...) 1

static int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *, FDCAN_TxHeaderTypeDef *, uint8_t *);
#endif /* HOST_FULL_FDCAN_H */
