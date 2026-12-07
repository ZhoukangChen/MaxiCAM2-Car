#ifndef LINE_FOLLOW_MOTOR_DRIVER_H
#define LINE_FOLLOW_MOTOR_DRIVER_H

#include <stdint.h>

void motor_driver_init_safe(void);
/* 中文注释：回写限幅和右轮固定补偿后的实际 PWM，供串口日志显示。 */
void motor_drive_forward(uint16_t *left_permille, uint16_t *right_permille);
void motor_coast(void);
void motor_brake_latched(void);

#endif
