/* 500 Hz TIM15 semaphore stub: ctrl_tick_wait() always reports a new tick. */
#ifndef HOST_FULL_CTRL_TICK_H
#define HOST_FULL_CTRL_TICK_H
#include <stdint.h>
int ctrl_tick_wait(uint32_t timeout_ticks);
#endif /* HOST_FULL_CTRL_TICK_H */
