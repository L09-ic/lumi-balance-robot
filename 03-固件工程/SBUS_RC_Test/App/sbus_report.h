/**
  ******************************************************************************
  * @file    sbus_report.h
  * @brief   把 SBUS 通道数据打印到 USART1（调试串口）
  ******************************************************************************
  */
#ifndef __SBUS_REPORT_H
#define __SBUS_REPORT_H

#ifdef __cplusplus
extern "C" {
#endif

/** 上电打印：接口信息、电源状态、DMA 缓冲区自检、通道表头 */
void Report_Banner(void);

/** 主循环周期调用：按配置的周期打印实时值 / 通道表 / 统计 / 极值 / 无信号提示 */
void Report_Tick(void);

#ifdef __cplusplus
}
#endif

#endif /* __SBUS_REPORT_H */
