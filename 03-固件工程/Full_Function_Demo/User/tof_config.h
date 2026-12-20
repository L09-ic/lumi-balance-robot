#ifndef FULL_TOF_CONFIG_H
#define FULL_TOF_CONFIG_H

/* ==========================================================================
 * TinyF / MINIF (DVP0501C1) laser range finder configuration
 * --------------------------------------------------------------------------
 * Two modules: UART7 (PE7 RX, "串口7") and USART10 (PE2 RX, "串口10").
 * Default wiring: UART7 = FRONT, USART10 = REAR.
 * TinyF UART: 115200 bps, 8N1, ASCII frame " DDDD, CC\n" (distance mm,
 * confidence 0..62), 30 Hz default.
 * ========================================================================== */

#define TOF_UART_BAUD               115200U

/* 1 = UART7 is the FRONT sensor, USART10 is REAR.
 * 0 = UART7 is REAR and USART10 is FRONT (swap if the wiring is reversed). */
#define TOF_UART7_IS_FRONT          1

/* Protocol validation (TinyF MINIF specs: 20..4500 mm, confidence 0..62).
 * Example code uses a 4000 mm upper limit; 4500 matches the current spec. */
#define TOF_DIST_MIN_MM             20U
#define TOF_DIST_MAX_MM             4500U
/* Manual says confidence 0..62, but the two modules measured by the user
 * (see the prior working laser test) report **100** (3 ASCII digits) at
 * ~94 fps.  Accept 0..100 and up to 3 digits so real frames are not dropped;
 * the earlier 0..62 / 2-digit limit rejected every real frame. */
#define TOF_CONF_MIN                1U
#define TOF_CONF_MAX                100U

/* A channel is online only while a valid frame arrived within this window. */
#define TOF_SENSOR_TIMEOUT_MS       200U

/* Front obstacle gradient (green -> red as distance decreases):
 *   >= 1000 mm : normal HOLD green
 *   1000..100 mm: linear RGB green -> red
 *   <= 100 mm  : pure red  (covers the requested 7..10 cm "nearest" zone)
 * The buzzer starts at <=100 mm and releases above 120 mm (20 mm hysteresis,
 * so it does not chatter around the threshold).  Below 70 mm the beep gets
 * faster.  Distances below 70 mm are also red + beeping. */
#define TOF_FRONT_WARN_FAR_MM       1000U
#define TOF_FRONT_WARN_NEAR_MM      100U
#define TOF_FRONT_ALERT_ENTER_MM    100U
#define TOF_FRONT_ALERT_EXIT_MM     120U

/* R7: the warning is active in every state except TRIPPED/LED_STOP.
 * This lets you test the ToF lights/buzzer with only the main board + sensor
 * 5 V (no SBUS link and no motor power; MONITOR/READY both work).  Only a
 * real stop/fault (TRIPPED / LED_STOP) suppresses the warning. */

/* Which 30-LED strips show the FRONT warning gradient:
 *   bit 0 = PA00 / TIM2_CH1 / g_strip_ambient1
 *   bit 1 = PA02 / TIM2_CH3 / g_strip_ambient2
 * Both strips have been state/ambient lights; default 0x03 drives both.  If
 * only one of them is physically at the front, use 0x01 or 0x02. */
#define TOF_FRONT_LED_MASK          0x03U

/* Warning beep pattern (MLT-5020 passive buzzer on PB15/TIM12_CH2). */
#define TOF_BEEP_HZ                 3000U
#define TOF_BEEP_ON_MS              80U
#define TOF_BEEP_OFF_MS             120U
#define TOF_BEEP_FAST_MM            70U
#define TOF_BEEP_FAST_ON_MS         45U
#define TOF_BEEP_FAST_OFF_MS        55U

#endif /* FULL_TOF_CONFIG_H */
