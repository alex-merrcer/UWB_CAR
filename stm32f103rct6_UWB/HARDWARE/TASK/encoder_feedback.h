#ifndef __ENCODER_FEEDBACK_H
#define __ENCODER_FEEDBACK_H

#include "sys.h"

typedef struct
{
    int32_t left_count;
    int32_t right_count;
    int16_t left_delta;
    int16_t right_delta;
    float left_speed_mps;
    float right_speed_mps;
    float left_steps_per_s;
    float right_steps_per_s;
    uint8_t ready;
    uint32_t update_time_ms;
} EncoderFeedback_t;

void encoder_feedback_init(void);
void encoder_feedback_process(uint32_t now_ms);
void encoder_feedback_reset_counts(void);
const EncoderFeedback_t *encoder_feedback_get(void);

#endif
