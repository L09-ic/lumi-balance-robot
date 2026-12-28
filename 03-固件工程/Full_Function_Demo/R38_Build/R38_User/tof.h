#ifndef FULL_TOF_H
#define FULL_TOF_H

#include "main.h"
#include "tof_protocol.h"

/* TinyF laser range finders on UART7 (PE7 RX) and USART10 (PE2 RX).
 * Channel numbering is logical (front/rear), not UART number; see
 * TOF_UART7_IS_FRONT in tof_config.h. */

#define TOF_CH_FRONT                0U
#define TOF_CH_REAR                 1U

typedef struct
{
    uint16_t distance_mm;   /* last valid frame's distance */
    uint16_t filtered_mm;   /* 50% EMA of valid frames, for LED colour only */
    uint8_t confidence;     /* last valid frame's confidence */
    uint8_t online;         /* a valid frame arrived within the timeout */
    uint8_t valid;          /* online + range + confidence filter */
    uint32_t age_ms;        /* age of the last valid frame */
    uint32_t frames;        /* valid frames */
    uint32_t bad_frames;    /* protocol/range-rejected frames */
    uint32_t bytes;         /* raw bytes received (0 = no UART signal at all) */
    uint32_t uart_errors;   /* UART error interrupts */
} TofSample;

/* Configure the two UARTs are already initialized by MX_UART7_Init() /
 * MX_USART10_Init(); this starts byte-wise interrupt reception and resets
 * the parsers.  Call once before the scheduler starts. */
void Tof_Init(void);

/* Snapshot one logical channel.  Returns 1 if the sensor is online (fresh
 * valid frame), 0 if offline; fields are always filled. */
int Tof_Get(uint8_t channel, TofSample *out);

/* Non-blocking buzzer warning, called periodically (10 ms) from AuxTask.
 * enabled should be 1 while the robot is not TRIPPED/LED_STOP.  Each channel
 * enters at <= TOF_FRONT_ALERT_ENTER_MM and releases above
 * TOF_FRONT_ALERT_EXIT_MM; rear beep can be disabled via
 * TOF_REAR_BUZZER_ENABLE.  Any active channel beeps (nearest one sets the
 * fast/slow rhythm; the earliest active channel sets the phase). */
void Tof_UpdateAlert(int enabled, uint32_t now);

/* Called from the shared HAL_UART_ErrorCallback for non-UART5 instances
 * (see Bsp/sbus.c).  Re-arms reception and invalidates the channel. */
void Tof_OnUartError(UART_HandleTypeDef *huart);

#endif /* FULL_TOF_H */
