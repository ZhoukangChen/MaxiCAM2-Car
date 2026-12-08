#ifndef LINE_FOLLOW_CONFIG_H
#define LINE_FOLLOW_CONFIG_H

/* 中文注释：此版本号随每个循线固件构建输出到串口启动信息。 */
#define LINE_FOLLOW_VERSION "0.6-vision-speed"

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
/* 中文注释：重校准后黑线变窄，直道短暂闪白容错放宽至 12 帧（300ms），避免误触发 FAULT_LINE。 */
#define LINE_SENSOR_LOST_SAMPLES_TO_FAULT 12U
/* 中文注释：从急弯边缘（|pos|>=4）或视觉急弯丢线时，允许强转找线的最大帧数（60*25ms=1500ms=1.5s）。 */
#define LINE_EDGE_RECOVERY_MIN_ABS_POS 4
#define LINE_EDGE_RECOVERY_MAX_SAMPLES 60U
/* 中文注释：v0.4 置信度分级阈值（0–100）；<40 判为噪点/丢线，40–69 中置信抑制微分，>=70 高置信正常控制。 */
#define LINE_CONFIDENCE_MID_MIN 40U
#define LINE_CONFIDENCE_HIGH_MIN 70U

/* 中文注释：起点 T 仍用补偿后的黑态数识别；测试场普通线约4路、T约8路。 */
#define LINE_START_T_MIN_BLACK_CHANNELS 6U
/* 中文注释：终点判定：视觉近处看到终点 T 后 800ms 窗口内，车底八路压上 >=5 路黑即锁刹；无视觉时全 8 路连续 4 帧兜底。 */
#define LINE_FINISH_T_REQUIRED_RAW_BLACK_CHANNELS 8U
#define LINE_FINISH_T_CONFIRM_SAMPLES 4U
#define VISION_FINISH_T_ARM_WINDOW_MS 800U
#define VISION_FINISH_T_SENSOR_MIN_RAW_BLACK 5U
#define LINE_T_CONFIRM_SAMPLES 2U
#define LINE_NORMAL_LINE_CONFIRM_SAMPLES 3U
#define LINE_START_T_TIMEOUT_MS 15000U
#define LINE_START_CLEAR_TIMEOUT_MS 5000U

/* 中文注释：TIM2 10kHz 慢衰减（驱动<->刹车）PWM；基础占空比 700‰，配套参数按比例放大，待地面赛道复测。 */
#define MOTOR_PWM_TIMER_ARR 1599U
#define MOTOR_MAX_DUTY_PERMILLE 950U
#define MOTOR_BASE_DUTY_PERMILLE 700U
/* 中文注释：此前 +2.9% 为快衰减下的估计；慢衰减下先归零观察直行表现，后续按实测再微调。 */
#define MOTOR_RIGHT_COMPENSATION_TENTHS_PERCENT 0U
/* 中文注释：从 0 线性升到 700‰，用时 850ms；待地面起步复测。 */
#define MOTOR_START_RAMP_DURATION_MS 850U
#define MOTOR_T_APPROACH_DUTY_PERMILLE 120U
/* 中文注释：700‰ 慢衰减 PD 初值（/10 后等效 Kp=56‰/格、Kd=20‰/格），配合大偏角降速；待赛道复测。 */
#define LINE_CONTROL_KP 560
#define LINE_CONTROL_KD 200
/* 中文注释：大偏角弯道降速与极限反转参数；|err|>=7 或边缘找线时外轮 +720‰、内轮 -300‰ 慢衰减反转。 */
#define LINE_CURVE_SLOW_ERR_THRESHOLD 5
#define LINE_CURVE_SLOW_SCALE_PERCENT 70U
#define LINE_SHARP_CURVE_ERR_THRESHOLD 7
#define MOTOR_SHARP_OUTER_PERMILLE 720
#define MOTOR_SHARP_INNER_REVERSE_PERMILLE (-300)
#define MOTOR_MAX_REVERSE_PERMILLE 350

/* 中文注释：v0.6 视觉弯道前瞻控速与急弯方向兜底参数（初值待赛道复测；超时/低置信自动回落 700‰）。 */
#define VISION_CONF_MIN 60U
#define VISION_STRAIGHT_BASE_DUTY_PERMILLE 820U
#define VISION_SHARP_CURVE_BASE_DUTY_PERMILLE 460U
#define VISION_SPEED_SLEW_STEP_PERMILLE 30U
#define VISION_CURVE_ASSIST_MIN_ABS 30

#endif
