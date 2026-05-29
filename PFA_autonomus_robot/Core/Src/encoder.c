#include "encoder.h"

volatile int32_t encoder_count_A = 0;
volatile int32_t encoder_count_B = 0;

void Encoder_Update(TIM_HandleTypeDef *htim,
                    int16_t *prev_raw,
                    volatile int32_t *total_count)
{
    int16_t raw   = (int16_t)__HAL_TIM_GET_COUNTER(htim);
    int16_t delta = raw - *prev_raw;
    *total_count += (int32_t)delta;
    *prev_raw     = raw;
}

float CalibrateEncoderCount(int32_t raw_count, float sign, float scale)
{
    return sign * scale * (float)raw_count;
}
