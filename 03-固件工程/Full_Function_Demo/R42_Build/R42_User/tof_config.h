#ifndef FULL_TOF_CONFIG_H
#define FULL_TOF_CONFIG_H

/* ==========================================================================
 * TinyF / MINIF (DVP0501C1) laser range finder configuration
 * --------------------------------------------------------------------------
 * Two modules: UART7 (PE7 RX, "串口7") and USART10 (PE2 RX, "串口10").
 * Default wiring: UART7 = FRONT, USART10 = REAR.
 * TinyF UART: 115200 bps, 8N1, ASCII frame " DDDD, CC\n" (distance mm,
 * confidence 0..100 in practice; manual says 0..62), ~94 fps on this batch.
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

/* R7/R9: the warning is active in every state except TRIPPED/LED_STOP.
 * This lets you test the ToF lights/buzzer with only the main board + sensor
 * 5 V (no SBUS link and no motor power; MONITOR/READY both work).  Only a
 * real stop/fault (TRIPPED / LED_STOP) suppresses the warning. */

/* R9 zone mapping: the two 30-LED side strips (PA00/PA02) each have a FRONT
 * zone and a REAR zone along the robot's length.  The front UART7 sensor
 * recolours only the front zone of each strip; the rear USART10 sensor
 * recolours only the rear zone.  Unaffected zones keep the normal state colour.
 *
 * R10 (user request): first 5 LEDs = front end, last 5 = rear end; the middle
 * 20 LEDs stay state-coloured.  Change these two values if a different count
 * is wanted (sum <= 30).  If a strip is mounted with its DIN/index 0 at the
 * REAR, set that strip's FRONT_AT_INDEX0 to 0. */
#define TOF_FRONT_ZONE_LEDS         5U
#define TOF_REAR_ZONE_LEDS          5U
#define TOF_STRIP1_FRONT_AT_INDEX0  1U   /* PA00 / g_strip_ambient1 */
#define TOF_STRIP2_FRONT_AT_INDEX0  1U   /* PA02 / g_strip_ambient2 */

/* R9: rear obstacle also triggers the same buzzer pattern ("后端同理").
 * Set to 0 if only the front sensor should beep. */
#define TOF_REAR_BUZZER_ENABLE      1U

/* R11 LED flicker control -------------------------------------------------
 * The sensors deliver ~94 frames/s, and raw distance jitter was changing the
 * LED colour (and re-sending 3 copies) on nearly every frame; that also
 * flooded the single-wire LED bus and made the strips flicker.
 *   - Tof_Get().filtered_mm is a 50% EMA of the last raw frames, used only
 *     for the LED colour (telemetry and buzzer still use the raw value);
 *   - warning colours are quantised to TOF_LED_COLOR_STEP steps;
 *   - dynamic warning updates are rate-limited to one per TOF_LED_UPDATE_MS
 *     and sent with TOF_LED_WARN_COPIES frames instead of 3.
 * Raise TOF_LED_UPDATE_MS / TOF_LED_COLOR_STEP for even calmer strips. */
#define TOF_LED_UPDATE_MS           40U
#define TOF_LED_COLOR_STEP          8U
#define TOF_LED_WARN_COPIES         2U

/* Warning beep pattern (MLT-5020 passive buzzer on PB15/TIM12_CH2). */
#define TOF_BEEP_HZ                 3000U
#define TOF_BEEP_ON_MS              80U
#define TOF_BEEP_OFF_MS             120U
#define TOF_BEEP_FAST_MM            70U
#define TOF_BEEP_FAST_ON_MS         45U
#define TOF_BEEP_FAST_OFF_MS        55U

#endif /* FULL_TOF_CONFIG_H */
