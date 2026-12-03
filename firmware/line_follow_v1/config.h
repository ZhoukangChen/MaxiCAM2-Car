#ifndef LINE_FOLLOW_CONFIG_H
#define LINE_FOLLOW_CONFIG_H

/* 中文注释：白底历史读数为 0xFF，因此第一版按黑线位为 0 解码。 */
#define LINE_SENSOR_BLACK_ACTIVE_LOW 1U

/*
 * 中文注释：安全闸默认关闭循线驱动。
 * 先在串口日志中确认白底、黑线和 X1 的车体左右位置，再由维护代码的人改为 1。
 */
#define LINE_SENSOR_CONFIGURATION_CONFIRMED 0U

/*
 * 中文注释：0 表示将 raw bit7/X1 当作车体最左探头；1 表示反转 X1-X8 顺序。
 * 这个方向必须按车头朝前观察实物后确认，不能凭图纸视角猜。
 */
#define LINE_SENSOR_ORDER_REVERSED 0U

#define LINE_SENSOR_SAMPLE_PERIOD_MS 25U
#define LINE_SENSOR_SUCCESS_SAMPLES_TO_READY 5U
#define LINE_SENSOR_LOST_SAMPLES_TO_FAULT 3U

/* 中文注释：横向 T 标记应同时覆盖大部分八路探头，阈值留作现场日志校准。 */
#define LINE_T_MIN_BLACK_CHANNELS 6U
#define LINE_T_CONFIRM_SAMPLES 2U
#define LINE_NORMAL_LINE_CONFIRM_SAMPLES 3U
#define LINE_START_T_TIMEOUT_MS 15000U
#define LINE_START_CLEAR_TIMEOUT_MS 5000U

/* 中文注释：PWM 暂设 10kHz；首次上车前先架空验证方向和最低起转占空比。 */
#define MOTOR_PWM_TIMER_ARR 1599U
#define MOTOR_MAX_DUTY_PERMILLE 500U
#define MOTOR_BASE_DUTY_PERMILLE 280U
#define MOTOR_T_APPROACH_DUTY_PERMILLE 180U
#define LINE_CONTROL_KP 22
#define LINE_CONTROL_KD 5

#endif
