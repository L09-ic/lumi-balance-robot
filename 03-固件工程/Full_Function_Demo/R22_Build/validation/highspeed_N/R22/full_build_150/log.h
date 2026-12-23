/* Host replacement for User/log.c: log_write() appends to a large memory
 * buffer instead of the 16 KiB USART ring; log_free() reports remaining space.
 * Extra helpers let verify_full_state.py inspect what the firmware printed. */
#ifndef HOST_FULL_LOG_H
#define HOST_FULL_LOG_H
#include <stdint.h>

void log_init(void);
void log_write(const char *text);
uint32_t log_free(void);
uint32_t log_dropped(void);

/* Host-test accessors (not part of production log.h). */
const char *log_data(void);
uint32_t log_len(void);
void log_clear(void);
#endif /* HOST_FULL_LOG_H */
