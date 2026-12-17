#ifndef LINE_FOLLOW_MOTOR_DRIVER_H
#define LINE_FOLLOW_MOTOR_DRIVER_H

#include <stdint.h>

void motor_driver_init_safe(void);
/* 中文注释：支持有符号 PWM（正=正转，负=慢衰减反转，0=单轮刹车/双零滑行）；回写实际输出。 */
void motor_drive_signed(int16_t *left_permille, int16_t *right_permille);
void motor_coast(void);
void motor_brake_hold(void);
void motor_brake_latched(void);

#endif
