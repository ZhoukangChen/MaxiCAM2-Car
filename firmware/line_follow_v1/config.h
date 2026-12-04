#ifndef LINE_FOLLOW_CONFIG_H
#define LINE_FOLLOW_CONFIG_H

/* 中文注释：白底历史读数为 0xFF，因此第一版按黑线位为 0 解码。 */
#define LINE_SENSOR_BLACK_ACTIVE_LOW 1U

/* 中文注释：用户报告 L2 偏弱；L1、L3 同时识别为黑线时，将 L2 补为黑线。 */
#define LINE_L2_NEIGHBOR_FILL_ENABLE 1U

/*
 * 中文注释：当前测试场白底、黑线极性与 X1 车体方向已确认，设为 1 后 B1 可启动循线。
 * 若更换安装方向或新场地复测发现极性/位序不符，先改回 0 并只读复核。
 */
#define LINE_SENSOR_CONFIGURATION_CONFIRMED 1U

/*
 * 中文注释：0 表示 raw bit7/X1 是车体左侧；用户确认车头前进时 L1/X1 在左、L8/X8 在右。
 * 若重新安装后左右相反，改为 1 反转位序。
 */
#define LINE_SENSOR_ORDER_REVERSED 0U

#define LINE_SENSOR_SAMPLE_PERIOD_MS 25U
#define LINE_SENSOR_SUCCESS_SAMPLES_TO_READY 5U
#define LINE_SENSOR_LOST_SAMPLES_TO_FAULT 3U

/* 中文注释：黑态通道数阈值，不是灰度值；测试场普通线为 4 路、T 为 8 路，6 仅作初始值。 */
#define LINE_T_MIN_BLACK_CHANNELS 6U
#define LINE_T_CONFIRM_SAMPLES 2U
#define LINE_NORMAL_LINE_CONFIRM_SAMPLES 3U
#define LINE_START_T_TIMEOUT_MS 15000U
#define LINE_START_CLEAR_TIMEOUT_MS 5000U

/* 中文注释：PWM 暂设 10kHz；首次上车前先架空验证方向和最低起转占空比。 */
#define MOTOR_PWM_TIMER_ARR 1599U
#define MOTOR_MAX_DUTY_PERMILLE 1000U
#define MOTOR_BASE_DUTY_PERMILLE 750U
/* 中文注释：从 0 线性升到 750‰；750‰ 仅通过架空短脉冲，地面起步与赛道速度仍待验证。 */
#define MOTOR_START_RAMP_DURATION_MS 1000U
#define MOTOR_T_APPROACH_DUTY_PERMILLE 180U
#define LINE_CONTROL_KP 22
#define LINE_CONTROL_KD 5

#endif
