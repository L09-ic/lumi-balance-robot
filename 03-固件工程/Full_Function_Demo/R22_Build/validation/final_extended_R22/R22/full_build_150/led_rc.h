/* VRA LED diagnostics derived from the injected SBUS frame; PE13 PWM is not
 * exercised.  Used only by aux_telemetry(). */
#ifndef HOST_FULL_LED_RC_H
#define HOST_FULL_LED_RC_H
#include <stdint.h>
uint16_t LEDRC_GetRaw(void);
uint8_t LEDRC_GetDuty(void);
uint8_t LEDRC_IsOnline(void);
uint32_t LEDRC_GetFrames(void);
#endif /* HOST_FULL_LED_RC_H */
