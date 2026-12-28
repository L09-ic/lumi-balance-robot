#ifndef FULL_LOG_H
#define FULL_LOG_H

#include <stdint.h>

/* Non-blocking USART1 telemetry queue.
 *
 * The 500 Hz control task only formats a line and appends it to a ring buffer;
 * a lower-priority telemetry task drains the ring to USART1.  The control loop
 * therefore never waits for the 115200 baud UART, even during the post-stop
 * R30/T30 replay burst.
 */
void log_init(void);
void log_task(void *arg);
void log_write(const char *text);
uint32_t log_free(void);
uint32_t log_dropped(void);

#endif /* FULL_LOG_H */
