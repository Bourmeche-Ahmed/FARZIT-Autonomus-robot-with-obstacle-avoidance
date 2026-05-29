#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "main.h"

/* Send telemetry string over USART (existing behaviour) */
void Telem_Send(const char *msg);

/* In-memory ring buffer of recent telemetry strings for debugger/live-expression
 * inspection. Each entry is null-terminated. Inspect `telem_ring` and
 * `telem_head`/`telem_count` from your debugger to see recent messages.
 */
#define TELEM_RING_COUNT  32
#define TELEM_MSG_MAX     128
extern char telem_ring[TELEM_RING_COUNT][TELEM_MSG_MAX];
extern uint32_t telem_head; /* index of next write (0..TELEM_RING_COUNT-1) */
extern uint32_t telem_count; /* number of valid messages stored (<=TELEM_RING_COUNT) */

/* Helper to copy the most recent message into a buffer (thread-safe-ish). */
void Telem_GetRecent(char *out_buf, uint32_t buf_len, uint32_t index_from_newest);

#endif /* TELEMETRY_H */
