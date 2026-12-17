#ifndef LINE_FOLLOW_CONTROL_H
#define LINE_FOLLOW_CONTROL_H

#include <stdint.h>

typedef struct {
    uint8_t black_mask;
    uint8_t black_count;
    uint8_t raw_black_count;
    uint8_t valid;
    uint8_t l2_filled;
    uint8_t confidence;
    int16_t position;
} LineEstimate;

LineEstimate line_estimate_from_raw(uint8_t raw);
LineEstimate line_estimate_from_raw_tracked(uint8_t raw,
                                            int16_t reference_pos,
                                            uint8_t has_reference);
uint8_t line_is_start_t_marker(const LineEstimate *estimate);
uint8_t line_is_finish_t_marker(const LineEstimate *estimate);
void line_control_duty(int16_t error, int16_t previous_error,
                       uint16_t base_permille,
                       int16_t *left_permille, int16_t *right_permille);

#endif
