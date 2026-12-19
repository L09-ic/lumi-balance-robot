#ifndef __MOTOR_TEST_H__
#define __MOTOR_TEST_H__

#include <stdint.h>

/* Called once after bsp_can_init().  Sends the CTRL_MODE probe frames. */
void dm_test_init(void);

/* Call from the main loop (about every 1 ms). */
void dm_test_task(void);

/* Called from the FDCAN Rx interrupt for every standard frame. */
void dm_test_on_frame(uint8_t bus, uint16_t id, const uint8_t *data, uint8_t len);

/* 1 if all six motors answered on the expected MST ID and are enabled. */
uint8_t dm_test_all_ok(void);

#endif /* __MOTOR_TEST_H__ */
