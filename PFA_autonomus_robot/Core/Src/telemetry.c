#include "telemetry.h"
#include <string.h>

void Telem_Send(const char *msg)
{
    HAL_USART_Transmit(&husart2,
                       (uint8_t *)msg,
                       (uint16_t)strlen(msg),
                       50);
}
