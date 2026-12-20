#ifndef FULL_TOF_PROTOCOL_H
#define FULL_TOF_PROTOCOL_H

#include <stdint.h>

/* Pure TinyF ASCII protocol state machine and warning helpers.
 * No HAL/FreeRTOS dependency: compiled both for the firmware and host tests.
 *
 * Frame: " 327, 61\n"
 *   Head 0x20 | distance 1..5 ASCII digits (mm) | ", " | confidence 1..3 digits | '\n'
 * '\r' before '\n' is tolerated. */

typedef struct
{
    uint8_t state;
    uint8_t len;
    char buf[6];
    uint16_t last_mm;
    uint8_t last_conf;
    uint32_t frames_ok;
    uint32_t frames_bad;
    uint32_t bytes;
} TofParser;

void TofParser_Reset(TofParser *p);

/* Feed one received byte.  Returns 1 when a complete, in-range frame was
 * parsed (values written to *mm and *conf); returns 0 otherwise. */
int TofParser_Feed(TofParser *p, uint8_t byte, uint16_t *mm, uint8_t *conf);

/* Green (0,255,0) at >= TOF_FRONT_WARN_FAR_MM -> red (255,0,0) at
 * <= TOF_FRONT_WARN_NEAR_MM, linear in between.  b is always 0. */
void Tof_WarningColor(uint16_t mm, uint8_t *r, uint8_t *g, uint8_t *b);

/* Non-blocking buzzer gate: 1 = tone at this moment, 0 = silent. */
int Tof_BuzzerPhase(uint32_t ms_since_alert, uint16_t mm);

#endif /* FULL_TOF_PROTOCOL_H */
