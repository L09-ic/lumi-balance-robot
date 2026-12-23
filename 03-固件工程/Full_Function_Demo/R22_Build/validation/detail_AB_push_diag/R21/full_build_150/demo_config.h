/**
  ******************************************************************************
  * @file    demo_config.h
  * @brief   电池电量显示 Demo 的可配置参数（改这里即可适配不同灯带/电池）
  ******************************************************************************
  * 硬件平台 : 达妙 DM-MC-Board02 (STM32H723VGT6, 24MHz 晶振, 480MHz 主频)
  *
  * 本文件集中存放所有"需要按实际硬件修改"的参数，其余代码不用动。
  ******************************************************************************
  */
#ifndef __DEMO_CONFIG_H__
#define __DEMO_CONFIG_H__

/* ==========================================================================
 * 1. WS2812 灯带
 * ========================================================================== */

/* ---------- 1.1 电量指示灯带：PE09 / TIM1_CH1 ---------- */

/** 电量指示灯珠数量（当前 33 颗，按实际灯带修改） */
#define WS2812_BATTERY_LED_NUM      33U

/** 电量灯亮度 0~100（当前 20%，觉得暗/亮就改这里） */
#define BATTERY_LED_BRIGHTNESS      20U

/* ---------- 1.2 氛围灯带：PA00 / TIM2_CH1，PA02 / TIM2_CH3 ---------- */

/** 每条氛围灯带的灯珠数量（当前 30 颗 x 2 条） */
#define WS2812_AMBIENT_LED_NUM      30U

/** 氛围灯亮度 0~100（当前 30%） */
#define AMBIENT_LED_BRIGHTNESS      30U

/** 氛围灯颜色 R/G/B（0~255），默认纯蓝色 */
#define AMBIENT_LED_R               0U
#define AMBIENT_LED_G               0U
#define AMBIENT_LED_B               255U

/** 每次"显示内容变化"时连续发送的帧数。
 *  WS2812 没有校验，某一帧可能被灯带误读（表现为突然闪亮一下）。
 *  连发 3 帧时，即使第 1 帧被读错，后面正确的帧也会在约 3ms 内覆盖它，
 *  肉眼几乎看不到闪。静态画面不需要周期刷新。
 */
#define LED_FRAME_COPIES            3U

/** 是否使能板载"对外 5V" DCDC（PC15 = 1 打开）。
 *  正常用 1；如果板子 5V 输出损坏、改用外部 5V 电源给灯带供电，
 *  改成 0 可以让 U10 停止工作，避免短路时反复打嗝发热。
 */
#define DEMO_ENABLE_EXTERNAL_5V     1

/** 定时器计数时钟 (Hz)。
 *  APB1/APB2 = 120MHz，分频系数不为 1 时定时器时钟 x2 = 240MHz。
 *  TIM1(PE09) 和 TIM2(PA00/PA02) 都用这个时钟；改了系统时钟要同步改这里。
 */
#define WS2812_TIM_CLK_HZ           240000000UL

/* ==========================================================================
 * 2. 电池采样
 * ========================================================================== */

/** 电池串数：6S 锂电池填 6 */
#define BATTERY_CELL_COUNT          6U

/** 板上电源电压采样分压比：R86=100k，R87=10k，比值 = (100k+10k)/10k = 11 */
#define BATTERY_DIVIDER_NUM         11U
#define BATTERY_DIVIDER_DEN         1U

/** ADC 参考电压 (mV)。板上 VREF+ 接 3.3V。 */
#define BATTERY_ADC_VREF_MV         3300U

/** 16 位 ADC 满量程 */
#define BATTERY_ADC_FULL_SCALE      65535U

/** 电压校准系数（千分比）。1000 = 不校准。
 *  用万用表实测电池电压，与串口打印值比较：
 *  新系数 = 1000 * 实测电压 / 打印电压
 */
#define BATTERY_CAL_GAIN_PERMILLE   1000U

/** 滑动平均深度：每 10ms 采一次，32 点约等于 320ms 的平均窗口 */
#define BATTERY_FILTER_DEPTH        32U

/** 电池电压低于该值认为"没有接电池/采样异常"(mV) */
#define BATTERY_VALID_MIN_MV        5000UL

/** 电池电压高于该值认为"采样异常"(mV)。6S 满电 25.2V，留一点余量 */
#define BATTERY_VALID_MAX_MV        30000UL

/* ==========================================================================
 * 3. 电量显示
 * ========================================================================== */

/** 电量条方向：
 *  0 = 从第 1 颗灯珠(LED0)开始点亮
 *  1 = 从最后一颗灯珠开始点亮（方向翻转，当前使用）
 */
#define BATTERY_LED_REVERSE         1

/** 低于该电量(%)时灯带闪烁报警 */
#define BATTERY_LOW_ALARM_PERCENT   10U

/** 灯带刷新周期 (ms) */
#define LED_REFRESH_PERIOD_MS       200U

/** 低电量闪烁的半周期 (ms) */
#define LED_BLINK_PERIOD_MS         500U

/** 上电时是否播放一个"逐颗点亮"的自检动画 (1=播放, 0=跳过) */
#define DEMO_STARTUP_ANIMATION      1

/** 静态显示测试（用于定位灯带偶发闪亮）：
 *  0 = 正常刷新（电量灯 200ms、氛围灯 1s 各发一帧）
 *  1 = 上电只发一帧，之后不再发送任何数据
 *      如果设为 1 后灯带仍然偶尔闪亮，说明不是数据/时序问题，
 *      而是电源、地线或 3.3V 数据电平的硬件问题。
 */
#define DEMO_LED_STATIC_TEST        0

/** 自检动画每颗灯珠的间隔 (ms)。32 颗 x 25ms ≈ 0.8s */
#define DEMO_STARTUP_STEP_MS        25U

/* ==========================================================================
 * 4. 周期与调试
 * ========================================================================== */

/** 电池采样周期 (ms)，建议 10ms，不要小于 ADC 的转换周期 */
#define BATTERY_SAMPLE_PERIOD_MS    10U

/** 串口打印周期 (ms) */
#define DEBUG_PRINT_PERIOD_MS       1000U

/** 是否使能 USART1 调试打印 (1=使能, 0=关闭)。
 *  USART1: PA9=TX, PA10=RX, 波特率见下，8N1。
 *  用 USB 转 TTL 接板子的 UART1 插座即可在电脑上看电压/电量。
 */
#define DEMO_DEBUG_UART             1

/** 调试串口波特率 */
#define DEMO_DEBUG_UART_BAUD        115200U

/* ==========================================================================
 * 5. 大功率 LED 驱动模块测试（PWM 控制，PE13）
 * ========================================================================== */

/** 1 = 上电后自动运行"亮->暗->亮 x4"自检（调试用）；
 *  0 = 不运行自检，PE13 由 SBUS 遥控 VRA 通道控制（正常使用，默认）。 */
#define LED_DRIVER_TEST_ENABLE      0

/** PWM 频率 (Hz)，模块要求 250Hz */
#define LED_DRIVER_PWM_FREQ_HZ      250U

/** 软件 PWM 一个周期的步数（分辨率）。tick = 250Hz x 100 = 25kHz */
#define LED_DRIVER_PWM_STEPS        100U

/** 单向渐变时间 (ms)：亮->暗、或暗->亮，各持续多久 */
#define LED_DRIVER_FADE_MS          1000U

/** 测试的最大亮度（0~100）。大功率 LED 全亮可能很刺眼/电流很大，
 *  可以先改成 50 之类的小值试。默认 100 = 全亮。 */
#define LED_DRIVER_MAX_DUTY         100U

/** 重复次数：一次 = 亮->暗->亮；共重复 4 次后一直熄灭 */
#define LED_DRIVER_TEST_CYCLES      4U

/** 模块 PWM 极性：1 = 高电平亮；0 = 低电平亮（反相） */
#define LED_DRIVER_ACTIVE_HIGH      1

/** TIM6 计数时钟 (Hz)。APB1=120MHz，定时器时钟 x2 = 240MHz */
#define LED_DRIVER_TIM_CLK_HZ       240000000UL

#if (LED_DRIVER_PWM_STEPS == 0U) || (LED_DRIVER_PWM_STEPS > 255U)
#error "LED_DRIVER_PWM_STEPS must be 1..255"
#endif

#if (LED_DRIVER_MAX_DUTY > LED_DRIVER_PWM_STEPS)
#error "LED_DRIVER_MAX_DUTY must be <= LED_DRIVER_PWM_STEPS"
#endif

/* ==========================================================================
 * 6. SBUS 遥控：VRA 通道控制大功率 LED 亮度
 * ========================================================================== */

/** 控制 LED 的 SBUS 通道（1~16）。
 *  FS-i6X 常见 10 通道映射：CH7=SWC、CH8=SWD、CH9=VRA、CH10=VRB，
 *  所以默认用 CH9（VRA）。
 *  如果不对：串口每秒会打印 [RC] CH1..CH10，转动 VRA 看哪一列在变，
 *  把这里改成那一列即可；如果十列都不变，说明遥控器没把 VRA 分配到通道，
 *  要去遥控器 System -> Aux Switches 里给 VRA 分配一个通道。 */
#define SBUS_LED_CHANNEL            9U

/** SBUS 11bit 原始值范围（标准 172~1811，中位 992） */
#define SBUS_LED_RAW_MIN            172U
#define SBUS_LED_RAW_MAX            1811U

/** 端点死区：靠近 min/max 的这段直接判 0% / 100%，
 *  避免遥控器端点不到 172/1811 时灯不能完全灭/最亮。 */
#define SBUS_LED_DEADBAND           30U

/** 方向：0 = 通道值越大越亮（VRA 最小值灭、最大值最亮）；
 *  1 = 反向（VRA 方向相反时用）。 */
#define SBUS_LED_REVERSE            0

/** 超过这么久没收到有效帧，或收到失控保护/掉帧标志 → 立即熄灭 */
#define SBUS_LED_TIMEOUT_MS         100U

/** 亮度更新周期 (ms) */
#define SBUS_LED_UPDATE_MS          10U

/** 每 10ms 亮度最多变化多少（0~100）。5 = 全行程约 200ms，过渡平滑 */
#define SBUS_LED_SLEW_STEP          5U

#if (SBUS_LED_CHANNEL < 1U) || (SBUS_LED_CHANNEL > 16U)
#error "SBUS_LED_CHANNEL must be 1..16"
#endif

#if (SBUS_LED_RAW_MAX <= (SBUS_LED_RAW_MIN + (2U * SBUS_LED_DEADBAND)))
#error "SBUS_LED_RAW_MAX too small for SBUS_LED_DEADBAND"
#endif

#if (SBUS_LED_SLEW_STEP == 0U) || (SBUS_LED_SLEW_STEP > 100U)
#error "SBUS_LED_SLEW_STEP must be 1..100"
#endif

/* ==========================================================================
 * 7. 板载蜂鸣器启动音效（MLT-5020, PB15 / TIM12_CH2）
 * ========================================================================== */

/** 1 = 上电自动播放启动音效；0 = 不播放 */
#define DEMO_BUZZER_ENABLE          1

#endif /* __DEMO_CONFIG_H__ */
