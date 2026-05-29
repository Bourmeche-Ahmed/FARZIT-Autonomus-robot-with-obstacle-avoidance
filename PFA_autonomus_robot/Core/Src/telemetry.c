#include "telemetry.h"
#include <string.h>
#include <stdio.h>

/* ring buffer storage */
char telem_ring[TELEM_RING_COUNT][TELEM_MSG_MAX];
uint32_t telem_head = 0u;
uint32_t telem_count = 0u;

static void telem_store(const char *msg)
{
    if (msg == NULL) return;
    /* copy up to TELEM_MSG_MAX-1 chars */
    strncpy(telem_ring[telem_head], msg, TELEM_MSG_MAX - 1);
    telem_ring[telem_head][TELEM_MSG_MAX - 1] = '\0';
    telem_head = (telem_head + 1u) % TELEM_RING_COUNT;
    if (telem_count < TELEM_RING_COUNT) telem_count++;
}

void Telem_GetRecent(char *out_buf, uint32_t buf_len, uint32_t index_from_newest)
{
    if (out_buf == NULL || buf_len == 0) return;
    if (index_from_newest >= telem_count) {
        out_buf[0] = '\0';
        return;
    }
    uint32_t idx = (telem_head + TELEM_RING_COUNT - 1 - index_from_newest) % TELEM_RING_COUNT;
    strncpy(out_buf, telem_ring[idx], buf_len - 1);
    out_buf[buf_len - 1] = '\0';
}

void Telem_Send(const char *msg)
{
    /* store in ring for debugger inspection */
    telem_store(msg);

    /* still send over USART if connected */
    HAL_USART_Transmit(&husart2,
                       (uint8_t *)msg,
                       (uint16_t)strlen(msg),
                       50);
}
