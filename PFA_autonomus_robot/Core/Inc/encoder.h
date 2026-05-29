#ifndef ENCODER_H
#define ENCODER_H

#include "main.h"

/* cumulative encoder counts (defined in encoder.c) */
extern volatile int32_t encoder_count_A;
extern volatile int32_t encoder_count_B;

void Encoder_Update(TIM_HandleTypeDef *htim,
                    int16_t *prev_raw,
                    volatile int32_t *total);
float CalibrateEncoderCount(int32_t raw, float sign, float scale);

#endif /* ENCODER_H */
