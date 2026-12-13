#ifndef LINE_FOLLOW_ENCODER_H
#define LINE_FOLLOW_ENCODER_H

#include <stdint.h>

void encoder_init(void);
void arc_reset_output(void);
void arc_drive(int16_t *l,int16_t *r);
void encoder_poll(void);
void encoder_delta(int16_t *left, int16_t *right);
void encoder_reset_segment(void);
void encoder_get_segment(int32_t *left_ticks, int32_t *right_ticks);

/*
 * 编码器闭环比例驱动：按 ratio_l : ratio_r（百分数，如 100:100 直行，35:100 左画弧）
 * 通过 PID 实时同步左右轮脉冲，自动抵消左右电机阻力差与电量波动。
 */
void encoder_drive_ratio(int16_t base_pwm, int32_t ratio_l, int32_t ratio_r,
                         int16_t *left_duty, int16_t *right_duty);

/*
 * 编码器闭环轮差跟踪：实时令 (seg_r - seg_l) 跟踪 target_r_minus_l，
 * 用于连续平滑正弦弧线绕障（正值向左弯，负值向右弯）。
 */
void encoder_drive_diff(int16_t base_pwm, int32_t target_r_minus_l,
                        int16_t *left_duty, int16_t *right_duty);

#endif
