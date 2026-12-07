#ifndef LINE_FOLLOW_CONTROL_H
#define LINE_FOLLOW_CONTROL_H

#include <stdint.h>

typedef struct {
    uint8_t black_mask;
    uint8_t black_count;
    uint8_t raw_black_count;
    uint8_t valid;
    uint8_t l2_filled;
    int16_t position;
} LineEstimate;

LineEstimate line_estimate_from_raw(uint8_t raw);
uint8_t line_is_start_t_marker(const LineEstimate *estimate);
uint8_t line_is_finish_t_marker(const LineEstimate *estimate);
void line_control_duty(int16_t error, int16_t previous_error,
                       uint16_t base_permille,
                       uint16_t *left_permille, uint16_t *right_permille);

#endif
