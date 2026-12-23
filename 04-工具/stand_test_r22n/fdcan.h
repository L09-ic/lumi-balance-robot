#include "main.h"
typedef struct { unsigned PSR,IR,CCCR,TXBRP; } Peripheral;
#define CLEAR_BIT(reg,bit) ((reg)=0)
#define HAL_FDCAN_AbortTxRequest(h,t) ((t)=0)
typedef struct { Peripheral *Instance; } FDCAN_HandleTypeDef;
static Peripheral port[2];
static FDCAN_HandleTypeDef hfdcan1={port}, hfdcan2={port+1};
typedef struct {unsigned Identifier,IdType,TxFrameType,RxFrameType,FDFormat,DataLength;} FDCAN_TxHeaderTypeDef;
typedef FDCAN_TxHeaderTypeDef FDCAN_RxHeaderTypeDef;
typedef struct {int IdType,FilterType,FilterConfig;} FDCAN_FilterTypeDef;
#define HAL_OK 0
#define FDCAN_STANDARD_ID 0
#define FDCAN_DATA_FRAME 0
#define FDCAN_CLASSIC_CAN 0
#define FDCAN_FILTER_MASK 0
#define FDCAN_FILTER_TO_RXFIFO0 0
#define FDCAN_PSR_BO 1
#define FDCAN_PSR_EP 2
#define FDCAN_CCCR_INIT 1
#define FDCAN_IR_RF0L 4
#define HAL_FDCAN_ConfigFilter(h,f) ((void)(f),0)
#define HAL_FDCAN_ConfigGlobalFilter(...) 0
#define HAL_FDCAN_Start(h) 0
#define HAL_FDCAN_GetRxFifoFillLevel(h,f) 0
#define HAL_FDCAN_GetRxMessage(...) 1
static int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *,FDCAN_TxHeaderTypeDef *,uint8_t *);
