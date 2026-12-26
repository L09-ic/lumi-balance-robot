/* Host SBUS frame interface.  Production sbus.c (UART5 DMA + parser) is not
 * compiled; replay_full.c feeds frames with SBUS_Poll()/SBUS_GetLatest(). */
#ifndef HOST_FULL_SBUS_H
#define HOST_FULL_SBUS_H
#include <stdint.h>

typedef struct {
    uint16_t ch[16];   /* 11-bit raw values, 172..1811, centre 992 */
    uint8_t flags;     /* bit2 frame lost, bit3 failsafe */
    uint8_t end_byte;
    uint32_t tick;     /* HAL tick when this frame arrived */
} sbus_frame_t;

void SBUS_Poll(void);
uint8_t SBUS_GetLatest(sbus_frame_t *out);
#endif /* HOST_FULL_SBUS_H */
