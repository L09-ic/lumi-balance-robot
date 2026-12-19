/**
  ******************************************************************************
  * @file    ws2812.h
  * @brief   WS2812/WS2812B 灯带驱动（多实例，PWM + DMA）
  ******************************************************************************
  * 一个 WS2812_Strip_t 实例就是一条灯带，需要：
  *   - 一个定时器 + 一个 PWM 通道（例如 TIM1_CH1 / TIM2_CH1 / TIM2_CH3）
  *   - 一个 DMA 流（每个通道一个，DMAMUX 请求对应 TIMx_CHy）
  *   - 一块帧缓存 led_num*3 字节 + 一块 DMA 缓存 (led_num*24+1) 个 uint32_t
  *
  * 原理：
  *   WS2812 单总线协议，每位固定 1.25us (800kHz)：
  *       "0" : T0H ≈ 0.4us 高
  *       "1" : T1H ≈ 0.8us 高
  *   定时器输出 800kHz PWM，DMA 把每个 bit 的 CCR 值搬到比较寄存器。
  *   缓冲区尾部多 1 个占位值，用来吸收 CCR 预装载的一拍延迟；
  *   DMA 完成回调里把 CCR 清 0，数据线保持真正的低电平。
  *
  * 注意：
  *   - 同一定时器的多个通道可以同时驱动多条灯带（如 TIM2_CH1 + TIM2_CH3），
  *     驱动内部不会去复位定时器计数器，避免打断另一个通道。
  *   - 帧间隔由 WS2812_MIN_GAP_MS 保证（>= 300us 复位）。
  ******************************************************************************
  */
#ifndef __WS2812_H__
#define __WS2812_H__

#include "main.h"

/** 一条灯带的运行实例 */
typedef struct
{
  TIM_HandleTypeDef *htim;      /**< 定时器句柄 */
  DMA_HandleTypeDef *hdma;      /**< 该通道对应的 DMA 句柄 */
  uint32_t channel;             /**< TIM_CHANNEL_x */

  uint16_t led_num;             /**< 灯珠数量 */
  uint8_t  brightness;          /**< 亮度 0~100 */

  uint8_t  *fb;                 /**< 帧缓存，led_num * 3 字节（R,G,B） */
  uint32_t *dma_buf;            /**< DMA 缓存，led_num*24+1 个 uint32_t */

  volatile uint8_t busy;        /**< 发送忙标志 */
  uint32_t start_tick;          /**< 本帧开始时刻 */
  uint32_t last_done_tick;      /**< 上一帧完成时刻 */
  uint8_t  done_valid;          /**< last_done_tick 是否有效 */
  uint32_t error_count;         /**< 发送超时 / DMA 错误次数（调试用） */
} WS2812_Strip_t;

/** 计算一条灯带需要的 DMA 缓存字数 */
#define WS2812_DMA_WORDS(led_num)   ((uint32_t)(led_num) * 24U + 1U)

/**
  * @brief  初始化一条灯带实例（需先初始化对应的定时器和 DMA）
  * @param  strip      实例指针
  * @param  htim       定时器句柄，如 &htim1
  * @param  channel    PWM 通道，如 TIM_CHANNEL_1
  * @param  hdma       该通道的 DMA 句柄
  * @param  led_num    灯珠数量
  * @param  fb         帧缓存，至少 led_num*3 字节
  * @param  dma_buf    DMA 缓存，至少 WS2812_DMA_WORDS(led_num) 个 uint32_t
  * @param  brightness 亮度 0~100
  */
void WS2812_StripInit(WS2812_Strip_t *strip, TIM_HandleTypeDef *htim, uint32_t channel,
                      DMA_HandleTypeDef *hdma, uint16_t led_num,
                      uint8_t *fb, uint32_t *dma_buf, uint8_t brightness);

/** @brief 设置单颗灯珠颜色（原始 RGB，Show 时统一按亮度缩放） */
void WS2812_SetPixel(WS2812_Strip_t *strip, uint16_t index, uint8_t r, uint8_t g, uint8_t b);

/** @brief 设置整条灯带颜色 */
void WS2812_SetAll(WS2812_Strip_t *strip, uint8_t r, uint8_t g, uint8_t b);

/** @brief 清空帧缓存（全黑），需要再调用 WS2812_Show 才输出 */
void WS2812_Clear(WS2812_Strip_t *strip);

/** @brief 设置亮度 0~100 (%) */
void WS2812_SetBrightness(WS2812_Strip_t *strip, uint8_t percent);

/**
  * @brief  把帧缓存通过 PWM+DMA 发送出去（非阻塞）
  * @note   上一帧没发完、或距离上一帧结束不足约 1ms（复位低电平）时，
  *         本次调用会被跳过，稍后重新调用即可。
  */
void WS2812_Show(WS2812_Strip_t *strip);

/**
  * @brief  连续发送多帧相同数据（推荐 3 帧）
  * @note   用于"内容变化时"刷新：如果某一帧被灯带误读，后面正确的帧会在
  *         几毫秒内覆盖它，肉眼几乎看不到闪；静态画面不需要周期刷新。
  */
void WS2812_ShowCopies(WS2812_Strip_t *strip, uint8_t copies);

/** @brief 一帧是否还在发送中 (1=忙) */
uint8_t WS2812_IsBusy(WS2812_Strip_t *strip);

/** @brief 阻塞等待当前帧发送完成 */
void WS2812_WaitDone(WS2812_Strip_t *strip, uint32_t timeout_ms);

/** @brief 获取灯珠数量 */
uint16_t WS2812_GetLedCount(WS2812_Strip_t *strip);

/** @brief 获取发送超时 / DMA 错误次数（调试用；正常应一直是 0） */
uint32_t WS2812_GetErrorCount(WS2812_Strip_t *strip);

#endif /* __WS2812_H__ */
