#ifndef LINE_FOLLOW_CONFIG_H
#define LINE_FOLLOW_CONFIG_H

/* 中文注释：此版本号随每个循线固件构建输出到串口启动信息。 */
#define LINE_FOLLOW_VERSION "3.3"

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
/* 中文注释：v0.4 置信度分级阈值（0–100）；<40 判为噪点/丢线，40–69 中置信抑制微分，>=70 高置信正常控制。 */
#define LINE_CONFIDENCE_MID_MIN 40U
#define LINE_CONFIDENCE_HIGH_MIN 70U

/* 中文注释：起点 T 仍用补偿后的黑态数识别；测试场普通线约4路、T约8路。 */
#define LINE_START_T_MIN_BLACK_CHANNELS 6U
/* 过起点并稳定压线后才允许识别终点。早段按原始 8 黑，18 s 后沿用 5 黑。 */
#define LINE_FINISH_T_REQUIRED_RAW_BLACK_CHANNELS 8U
#define LINE_FINISH_T_CONFIRM_SAMPLES 2U
#define FINISH_APPROACH_AFTER_MS 18000U
#define FINISH_APPROACH_BASE_DUTY_PERMILLE 400U
#define FINISH_APPROACH_MIN_RAW_BLACK 5U
#define LINE_T_CONFIRM_SAMPLES 2U
#define LINE_NORMAL_LINE_CONFIRM_SAMPLES 3U
#define LINE_START_CLEAR_TIMEOUT_MS 5000U

/* 原循线比例以 750‰ 归一化，采集速度见 CAPTURE_CRUISE_PWM。 */
#define MOTOR_PWM_TIMER_ARR 1599U
#define MOTOR_MAX_DUTY_PERMILLE 1000U
#define MOTOR_BASE_DUTY_PERMILLE 750U
/* 中文注释：循线与原地转向由闭环/对称满扭矩驱动（0%全局打折）；-20%实测右轮补偿仅用于开环避障直行段。 */
#define MOTOR_RIGHT_COMPENSATION_TENTHS_PERCENT 0
/* 采集起步斜坡，待实测。 */
#define MOTOR_START_RAMP_DURATION_MS 900U
#define MOTOR_T_APPROACH_DUTY_PERMILLE 120U
/* 750‰ 抑摆 PD 参数（Kp=340、Kd=280，稳定无摆头） */
#define LINE_CONTROL_KP 340
#define LINE_CONTROL_KD 280
/* 直道 err=0 保持 750‰；过弯按 |err| 线性降速（2%/格），极限弯外轮 +750‰、内轮 +60‰ 平滑过弯 */
#define LINE_CURVE_SLOW_STEP_PERCENT_PER_ERR 2U
#define MOTOR_NORMAL_CURVE_MIN_INNER_PERMILLE 120
#define LINE_SHARP_CURVE_ERR_THRESHOLD 7
#define MOTOR_SHARP_OUTER_PERMILLE 750
#define MOTOR_SHARP_INNER_REVERSE_PERMILLE 60
#define MOTOR_MAX_REVERSE_PERMILLE 850

/* v3.2 试验参数。87 tick/cm 按历史轮周估算，制动距离和图像延迟待地面实测。 */
#define OBS_WARN_HOLD_MS 180U
#define OBS_STOP_CLEARANCE_CM 20U
#define OBS_PIPELINE_MS 65U
#define OBS_DECEL_CM_S2 240U
#define OBS_TICKS_PER_CM 87U
#define OBS_MIN_BRAKE_CM 22U
#define OBS_MAX_BRAKE_CM 37U
#define OBS_MIN_CLEAR_CM 14U
#define OBS_QUIET_TICKS 3
/* 采集专用初值。只允许在清空障碍的赛道上运行，避障输出仅记录。 */
#define CAPTURE_CRUISE_PWM 550U
#define CAPTURE_PEAK_PWM 650
#define CAPTURE_LOST_LIMIT 4U
#define CAPTURE_RUN_LIMIT_MS 75000U
#define CAPTURE_START_LIMIT_MS 2500U
#define CAPTURE_ENCODER_TIMEOUT_MS 600U
#define CAPTURE_START_PWM 280U
#endif
